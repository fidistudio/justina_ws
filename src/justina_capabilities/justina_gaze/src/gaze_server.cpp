// Copyright 2026 Fidel Martinez
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "justina_gaze/gaze_server.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace justina_gaze
{

namespace
{

using namespace std::chrono_literals;

// The controller is there or not; this only covers DDS discovery.
constexpr auto kControllerTimeout = 3s;

/// Reads a pair of numbers, e.g. [lower, upper] or [pan, tilt].
[[nodiscard]] std::pair<double, double> getPair(
  const rclcpp_lifecycle::LifecycleNode & node, const std::string & name)
{
  const auto values = node.get_parameter(name).as_double_array();
  if (values.size() != 2) {
    throw std::invalid_argument{name + " must have two numbers"};
  }
  return {values[0], values[1]};
}

[[nodiscard]] double getPositive(
  const rclcpp_lifecycle::LifecycleNode & node, const std::string & name)
{
  const double value = node.get_parameter(name).as_double();
  if (!(value > 0.0)) {
    throw std::invalid_argument{name + " must be positive"};
  }
  return value;
}

[[nodiscard]] bool isFinite(const geometry_msgs::msg::Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

/// Whether the mode goes on until it is canceled or replaced.
[[nodiscard]] bool isContinuous(std::uint8_t mode)
{
  using Goal = justina_interfaces::action::Gaze::Goal;
  return mode != Goal::FIXED && mode != Goal::LOOK_AT_POINT && mode != Goal::SCAN;
}

}  // namespace

GazeServer::GazeServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode{"gaze", options}
{
  declare_parameter("pan_joint", "head_pan_joint");
  declare_parameter("tilt_joint", "head_tilt_joint");
  declare_parameter("neck_frame", "neck_link");
  declare_parameter("tilt_frame", "head_frame_link");
  declare_parameter("camera_frame", "camera_color_frame");
  declare_parameter("base_frame", "base_footprint");
  declare_parameter("fixed_frame", "odom");
  declare_parameter("pan_limits", std::vector<double>{-1.57, 1.57});
  declare_parameter("tilt_limits", std::vector<double>{-0.9, 0.5});
  declare_parameter("idle_pose", std::vector<double>{0.0, -0.3});
  declare_parameter("max_velocity", 1.0);
  declare_parameter("tolerance", 0.05);
  declare_parameter("track_rate_hz", 10.0);
  declare_parameter("path_lookahead_m", 1.5);
  declare_parameter("glance_period_s", 3.0);
  declare_parameter("glance_duration_s", 0.5);
  declare_parameter("target_lost_timeout_s", 2.0);
  declare_parameter("stuck_timeout_s", 2.0);
  declare_parameter("hold_time_s", 10.0);
}

GazeServer::CallbackReturn GazeServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  HeadConfig config;
  try {
    config = readHeadConfig();
    std::ignore = getPair(*this, "idle_pose");
    std::ignore = getPositive(*this, "path_lookahead_m");
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "invalid parameters: %s", error.what());
    return CallbackReturn::FAILURE;
  }
  m_limits = config.limits;

  m_tf = std::make_unique<tf2_ros::Buffer>(get_clock());
  // Without its own thread: this node's executor feeds the buffer.
  m_tfListener = std::make_unique<tf2_ros::TransformListener>(
    *m_tf, tf2_ros::TransformListener::RequiredInterfaces{*this}, false);
  m_head = std::make_unique<HeadCommander>(*this, *m_tf, std::move(config));

  m_planSubscription = create_subscription<nav_msgs::msg::Path>(
    "plan", 1,
    [this](nav_msgs::msg::Path::ConstSharedPtr plan) {
      m_observations.plan = std::move(plan);
    });
  m_odometrySubscription = create_subscription<nav_msgs::msg::Odometry>(
    "base/odom", rclcpp::SensorDataQoS{}.keep_last(1),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr odometry) {
      m_observations.odometry = std::move(odometry);
    });
  m_peopleSubscription = create_subscription<justina_interfaces::msg::PersonArray>(
    "perception/people", rclcpp::SensorDataQoS{}.keep_last(1),
    [this](justina_interfaces::msg::PersonArray::ConstSharedPtr people) {
      m_observations.people = std::move(people);
    });

  m_server = rclcpp_action::create_server<Gaze>(
    this, "gaze",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Gaze::Goal> goal) {
      return onGoal(*goal);
    },
    [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](std::shared_ptr<GoalHandle> goal) {onAccepted(std::move(goal));});
  return CallbackReturn::SUCCESS;
}

GazeServer::CallbackReturn GazeServer::on_activate(const rclcpp_lifecycle::State & state)
{
  if (!waitForController()) {
    RCLCPP_ERROR(get_logger(), "no controller listens to head_controller/joint_trajectory");
    return CallbackReturn::FAILURE;
  }
  LifecycleNode::on_activate(state);  // activates the publisher
  lookIdle();
  const std::chrono::duration<double> period{1.0 / get_parameter("track_rate_hz").as_double()};
  m_timer = create_timer(period, [this] {tick();});
  return CallbackReturn::SUCCESS;
}

GazeServer::CallbackReturn GazeServer::on_deactivate(const rclcpp_lifecycle::State & state)
{
  m_timer.reset();
  if (m_goal) {
    m_goal->abort(makeResult(Gaze::Result::PREEMPTED));
    m_goal.reset();
  }
  m_source.reset();
  m_holdUntil.reset();
  m_head->stop();
  return LifecycleNode::on_deactivate(state);
}

GazeServer::CallbackReturn GazeServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

GazeServer::CallbackReturn GazeServer::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

void GazeServer::release()
{
  m_timer.reset();
  m_goal.reset();
  m_server.reset();
  m_source.reset();  // before what it reads
  m_head.reset();
  m_planSubscription.reset();
  m_odometrySubscription.reset();
  m_peopleSubscription.reset();
  m_tfListener.reset();
  m_tf.reset();
  m_observations = {};
}

HeadConfig GazeServer::readHeadConfig() const
{
  const auto pan = getPair(*this, "pan_limits");
  const auto tilt = getPair(*this, "tilt_limits");
  if (pan.first >= pan.second || tilt.first >= tilt.second) {
    throw std::invalid_argument{"pan_limits and tilt_limits must be [lower, upper]"};
  }
  return {
    .panJoint = get_parameter("pan_joint").as_string(),
    .tiltJoint = get_parameter("tilt_joint").as_string(),
    .neckFrame = get_parameter("neck_frame").as_string(),
    .tiltFrame = get_parameter("tilt_frame").as_string(),
    .cameraFrame = get_parameter("camera_frame").as_string(),
    .limits = {{pan.first, tilt.first}, {pan.second, tilt.second}},
    .maxVelocity = getPositive(*this, "max_velocity"),
    .tolerance = getPositive(*this, "tolerance"),
    .minDuration = 1.0 / getPositive(*this, "track_rate_hz")};
}

rclcpp::Duration GazeServer::seconds(const std::string & parameter) const
{
  return rclcpp::Duration::from_seconds(get_parameter(parameter).as_double());
}

bool GazeServer::waitForController() const
{
  const auto deadline = std::chrono::steady_clock::now() + kControllerTimeout;
  while (!m_head->isControllerReady() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(50ms);
  }
  return m_head->isControllerReady();
}

rclcpp_action::GoalResponse GazeServer::onGoal(const Gaze::Goal & goal) const
{
  const auto reject = [this](const char * reason) {
      RCLCPP_WARN(get_logger(), "Goal rejected: %s", reason);
      return rclcpp_action::GoalResponse::REJECT;
    };
  if (!m_timer) {
    return reject("the Skill is not active");
  }
  if (goal.mode > Gaze::Goal::GUIDE) {
    return reject("unknown mode");
  }
  if (!std::isfinite(goal.pan) || !std::isfinite(goal.tilt) || !isFinite(goal.point.point)) {
    return reject("it has numbers that are not finite");
  }
  if (goal.mode == Gaze::Goal::LOOK_AT_POINT && goal.point.header.frame_id.empty()) {
    return reject("LOOK_AT_POINT needs the frame of the point");
  }
  const bool needsPerson =
    goal.mode == Gaze::Goal::TRACK_PERSON || goal.mode == Gaze::Goal::GUIDE;
  if (needsPerson && goal.person_id.empty()) {
    return reject("TRACK_PERSON and GUIDE need a person_id");
  }
  if (m_goal && goal.priority < m_goal->get_goal()->priority) {
    return reject("one with a higher priority is running");
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void GazeServer::onAccepted(std::shared_ptr<GoalHandle> goal)
{
  if (m_goal) {
    m_goal->abort(makeResult(Gaze::Result::PREEMPTED));
  }
  m_goal = std::move(goal);
  look(makeSource(*m_goal->get_goal()));
}

std::unique_ptr<TargetSource> GazeServer::makeSource(const Gaze::Goal & goal) const
{
  const auto makePath = [this] {
      return PathTarget{
      m_observations, *m_tf, get_parameter("base_frame").as_string(),
      get_parameter("path_lookahead_m").as_double()};
    };
  const auto makePerson = [this, &goal] {
      return PersonTarget{m_observations, goal.person_id, now(), seconds("target_lost_timeout_s")};
    };

  switch (goal.mode) {
    case Gaze::Goal::FIXED:
      return std::make_unique<FixedTarget>(PanTilt{goal.pan, goal.tilt});
    case Gaze::Goal::LOOK_AT_POINT:
      return std::make_unique<PointTarget>(
        *m_tf, goal.point, get_parameter("fixed_frame").as_string(), now(),
        seconds("target_lost_timeout_s"));
    case Gaze::Goal::TRACK_PERSON:
      return std::make_unique<PersonTarget>(makePerson());
    case Gaze::Goal::LOOK_AT_NAV_GOAL:
      return std::make_unique<NavGoalTarget>(m_observations);
    case Gaze::Goal::LOOK_ALONG_PATH:
      return std::make_unique<PathTarget>(makePath());
    case Gaze::Goal::SCAN:
      return std::make_unique<ScanTarget>(m_limits, goal.tilt);
    case Gaze::Goal::GUIDE:
      return std::make_unique<GuideTarget>(
        makePath(), makePerson(), now(), seconds("glance_period_s"),
        seconds("glance_duration_s"));
    default:
      throw std::logic_error{"onGoal let an unknown mode through"};
  }
}

void GazeServer::tick()
{
  const auto time = now();
  if (m_holdUntil && time >= *m_holdUntil) {
    lookIdle();
  }
  if (m_goal && m_goal->is_canceling()) {
    m_goal->canceled(makeResult(Gaze::Result::PREEMPTED));
    lookIdle();
  }

  const auto update = m_source->update(time, m_head->isOnTarget());
  if (update.status != TargetStatus::Lost && update.target) {
    m_head->aim(*update.target, time);
  }
  if (m_goal) {
    updateGoal(update.status, time);
  }
}

void GazeServer::updateGoal(TargetStatus status, const rclcpp::Time & now)
{
  if (const auto position = m_head->position()) {
    auto feedback = std::make_shared<Gaze::Feedback>();
    feedback->pan = static_cast<float>(position->pan);
    feedback->tilt = static_cast<float>(position->tilt);
    feedback->on_target = m_head->isOnTarget() && !m_head->isClipped();
    m_goal->publish_feedback(feedback);
  }

  switch (status) {
    case TargetStatus::Reached:
      // Out of range is an answer, not a failure of the Skill.
      m_goal->succeed(
        makeResult(m_head->isClipped() ? Gaze::Result::OUT_OF_RANGE : Gaze::Result::SUCCEEDED));
      m_goal.reset();
      m_holdUntil = now + seconds("hold_time_s");
      break;
    case TargetStatus::Lost:
      m_goal->succeed(makeResult(Gaze::Result::TARGET_LOST));
      lookIdle();
      break;
    case TargetStatus::Looking:
      if (!isContinuous(m_goal->get_goal()->mode) &&
        m_head->timeStuck(now) >= seconds("stuck_timeout_s"))
      {
        RCLCPP_ERROR(get_logger(), "the head does not reach the target; Goal aborted");
        m_goal->abort(makeResult(Gaze::Result::OUT_OF_RANGE));
        lookIdle();
      }
      break;
  }
}

void GazeServer::look(std::unique_ptr<TargetSource> source)
{
  m_source = std::move(source);
  m_holdUntil.reset();
  m_head->reset(now());
}

void GazeServer::lookIdle()
{
  m_goal.reset();
  const auto [pan, tilt] = getPair(*this, "idle_pose");
  look(std::make_unique<FixedTarget>(PanTilt{pan, tilt}));
}

std::shared_ptr<GazeServer::Gaze::Result> GazeServer::makeResult(std::uint8_t code)
{
  auto result = std::make_shared<Gaze::Result>();
  result->code = code;
  return result;
}

}  // namespace justina_gaze

RCLCPP_COMPONENTS_REGISTER_NODE(justina_gaze::GazeServer)
