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

#include "justina_navigation/follow_person_server.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.hpp"

namespace justina_navigation
{

namespace
{

using namespace std::chrono_literals;

constexpr auto kPeriod = 200ms;  // PerceivePeople sees up to 15 images per second

// The way that the person leaves behind is cleared in squares of kClearedSize, one each
// kClearedStep, when the person is already kClearedDistance away and marks it no more.
constexpr double kClearedSize{0.9};  // m; as wide as a person, not more
constexpr double kClearedStep{0.3};
constexpr double kClearedDistance{0.7};

}  // namespace

FollowPersonServer::FollowPersonServer(const rclcpp::NodeOptions & options)
: nav2::LifecycleNode{"follow_person", options}
{
  declare_parameter("follow_tree", "");
  declare_parameter("map_frame", "map");
  declare_parameter("base_frame", "base_footprint");
  declare_parameter("follow_distance", 1.0);
  declare_parameter("goal_update_distance", 0.2);
  declare_parameter("goal_update_angle", 0.35);
  declare_parameter("reacquire_radius", 3.0);
  declare_parameter("out_of_sight_s", 1.5);
  declare_parameter("lost_timeout_s", 8.0);
}

nav2::CallbackReturn FollowPersonServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  if (get_parameter("follow_tree").as_string().empty()) {
    RCLCPP_ERROR(get_logger(), "follow_tree must be the path of a tree of Nav2");
    return nav2::CallbackReturn::FAILURE;
  }
  m_tf = std::make_unique<tf2_ros::Buffer>(get_clock());
  // Without its own thread: this node's executor feeds the buffer.
  m_tfListener = std::make_unique<tf2_ros::TransformListener>(
    *m_tf, tf2_ros::TransformListener::RequiredInterfaces{*this}, false);
  m_navigator = create_action_client<NavigateToPose>("navigate_to_pose");
  for (const std::string costmap : {"local_costmap", "global_costmap"}) {
    m_costmaps.push_back(
      create_client<ClearCostmap>(costmap + "/clear_around_pose_" + costmap));
  }
  m_server = rclcpp_action::create_server<FollowPerson>(
    this, "navigation/follow_person",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPerson::Goal> goal) {
      return onGoal(*goal);
    },
    [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](std::shared_ptr<GoalHandle> goal) {onAccepted(std::move(goal));});
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn FollowPersonServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  m_isActive = true;
  createBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn FollowPersonServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  m_isActive = false;
  if (m_goal) {
    const auto goal = m_goal;
    goal->abort(finish(FollowPerson::Result::PREEMPTED));
  }
  destroyBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn FollowPersonServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  m_server.reset();
  m_costmaps.clear();
  m_navigator.reset();
  m_tfListener.reset();
  m_tf.reset();
  return nav2::CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse FollowPersonServer::onGoal(const FollowPerson::Goal & goal) const
{
  if (!m_isActive) {
    RCLCPP_WARN(get_logger(), "Goal rejected: the Skill is not active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  // NaN is not >= 0 either.
  if (!(goal.follow_distance >= 0.0F) || !(goal.lost_timeout_s >= 0.0F)) {
    RCLCPP_WARN(get_logger(), "Goal rejected: follow_distance or lost_timeout_s is negative");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void FollowPersonServer::onAccepted(std::shared_ptr<GoalHandle> goal)
{
  if (m_goal) {
    const auto old = m_goal;
    old->abort(finish(FollowPerson::Result::PREEMPTED));
  }
  const auto valueOr = [this](float value, const char * parameter) {
      return value > 0.0F ? value : get_parameter(parameter).as_double();
    };
  const auto request = goal->get_goal();
  m_followDistance = valueOr(request->follow_distance, "follow_distance");
  m_lostTimeout =
    rclcpp::Duration::from_seconds(valueOr(request->lost_timeout_s, "lost_timeout_s"));
  m_goal = std::move(goal);
  m_tracker.emplace(request->person_id, get_parameter("reacquire_radius").as_double());
  m_searchStart = now();
  m_destination.reset();
  m_lastCleared.reset();
  m_hasNavigationFailed = false;
  m_peopleSubscription = create_subscription<PersonArray>(
    "perception/people", [this](PersonArray::ConstSharedPtr people) {onPeople(*people);},
    nav2::qos::SensorDataQoS{1});
  m_timer = create_timer(kPeriod, [this] {tick();});
}

void FollowPersonServer::onPeople(const PersonArray & people)
{
  if (!m_tracker) {
    return;  // the executor already had the message when the Goal ended
  }
  const std::string before = m_tracker->personId();
  if (!m_tracker->update(people)) {
    return;
  }
  m_lastSeen = now();
  clearTrail();
  if (m_tracker->personId() != before) {
    RCLCPP_INFO(get_logger(), "following person %s", m_tracker->personId().c_str());
  }
}

void FollowPersonServer::tick()
{
  const auto goal = m_goal;  // finish() forgets it
  if (!goal) {
    return;
  }
  if (goal->is_canceling()) {
    goal->canceled(finish(FollowPerson::Result::STOPPED));
    return;
  }

  const bool isInSight = m_tracker->hasTarget() &&
    (now() - m_lastSeen).seconds() < get_parameter("out_of_sight_s").as_double();
  if (const auto robot = robotPosition(); robot && m_tracker->hasTarget()) {
    const auto & trail = m_tracker->trail();
    driveTo(isInSight ? goalBehind(trail, *robot, m_followDistance) : goalAtTheEnd(trail, *robot));
    using Feedback = FollowPerson::Feedback;
    publishFeedback(
      *robot, isInSight ? Feedback::TRACKING :
      m_isDriving ? Feedback::REACQUIRING : Feedback::SEARCHING);
  }

  if (isInSight || m_isDriving) {
    m_searchStart = now();
  }
  if (m_hasNavigationFailed || now() - m_searchStart > m_lostTimeout) {
    RCLCPP_WARN(
      get_logger(), "person %s is lost: %s", m_tracker->personId().c_str(),
      m_hasNavigationFailed ? "Nav2 finds no way" : "out of sight for too long");
    goal->succeed(finish(FollowPerson::Result::LOST));  // an answer, not a failure of the Skill
  }
}

void FollowPersonServer::publishFeedback(const Position & robot, std::uint8_t state)
{
  auto feedback = std::make_shared<FollowPerson::Feedback>();
  feedback->person_id = m_tracker->personId();
  feedback->distance_to_person =
    static_cast<float>(distance(robot, m_tracker->trail().back()));
  feedback->state = state;
  m_goal->publish_feedback(feedback);
}

std::shared_ptr<FollowPersonServer::FollowPerson::Result> FollowPersonServer::finish(
  std::uint8_t code)
{
  auto result = std::make_shared<FollowPerson::Result>();
  result->code = code;
  if (m_tracker->hasTarget()) {
    const auto & trail = m_tracker->trail();
    result->last_person_pose = toPose(goalAtTheEnd(trail, trail.front()));
  }
  stopDriving();
  m_timer.reset();
  m_peopleSubscription.reset();
  m_tracker.reset();
  m_goal.reset();
  return result;
}

std::optional<Position> FollowPersonServer::robotPosition() const
{
  try {
    const auto robot = m_tf->lookupTransform(
      get_parameter("map_frame").as_string(), get_parameter("base_frame").as_string(),
      tf2::TimePointZero);
    return Position{robot.transform.translation.x, robot.transform.translation.y};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

geometry_msgs::msg::PoseStamped FollowPersonServer::toPose(const FollowGoal & goal) const
{
  geometry_msgs::msg::PoseStamped pose;  // stamp 0: Nav2 uses the latest transform
  pose.header.frame_id = get_parameter("map_frame").as_string();
  pose.pose.position.x = goal.position.x;
  pose.pose.position.y = goal.position.y;
  pose.pose.orientation.z = std::sin(goal.yaw / 2.0);
  pose.pose.orientation.w = std::cos(goal.yaw / 2.0);
  return pose;
}

void FollowPersonServer::driveTo(const FollowGoal & goal)
{
  if (m_destination && !isFar(
      *m_destination, goal, get_parameter("goal_update_distance").as_double(),
      get_parameter("goal_update_angle").as_double()))
  {
    return;
  }
  NavigateToPose::Goal request;
  request.pose = toPose(goal);
  request.behavior_tree = get_parameter("follow_tree").as_string();

  const auto id = ++m_navigationId;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback = [this, id](std::shared_ptr<NavigationHandle> handle) {
      if (id != m_navigationId) {
        if (handle && !m_isDriving) {
          m_navigator->async_cancel_goal(handle);  // it was stopped before Nav2 answered
        }
      } else if (handle) {
        m_navigation = std::move(handle);
      } else {
        onNavigationEnd(rclcpp_action::ResultCode::ABORTED);
      }
    };
  options.result_callback = [this, id](const NavigationHandle::WrappedResult & result) {
      if (id == m_navigationId) {
        onNavigationEnd(result.code);
      }
    };
  m_navigation.reset();
  m_destination = goal;
  m_isDriving = true;
  m_navigator->async_send_goal(request, options);
}

void FollowPersonServer::onNavigationEnd(rclcpp_action::ResultCode code)
{
  m_isDriving = false;
  m_navigation.reset();
  m_hasNavigationFailed = code != rclcpp_action::ResultCode::SUCCEEDED;
}

void FollowPersonServer::stopDriving()
{
  ++m_navigationId;
  if (m_isDriving && m_navigation) {
    m_navigator->async_cancel_goal(m_navigation);
  }
  m_isDriving = false;
  m_navigation.reset();
}

void FollowPersonServer::clearTrail()
{
  const auto & trail = m_tracker->trail();
  const auto place = placeBefore(trail, kClearedDistance);
  if (place == trail.rend()) {
    return;
  }
  if (!m_lastCleared) {
    m_lastCleared = *place;
    clearAround(*place);
  }
  // In steps, because a fast person leaves gaps in the trail.
  for (double left = distance(*m_lastCleared, *place); left >= kClearedStep;
    left = distance(*m_lastCleared, *place))
  {
    const double fraction = kClearedStep / left;
    m_lastCleared = {
      std::lerp(m_lastCleared->x, place->x, fraction),
      std::lerp(m_lastCleared->y, place->y, fraction)};
    clearAround(*m_lastCleared);
  }
}

void FollowPersonServer::clearAround(const Position & place)
{
  const auto request = std::make_shared<ClearCostmap::Request>();
  request->pose = toPose({place, 0.0});
  request->reset_distance = kClearedSize;
  for (const auto & costmap : m_costmaps) {
    costmap->async_call(request, [](rclcpp::Client<ClearCostmap>::SharedFuture) {});
  }
}

}  // namespace justina_navigation

RCLCPP_COMPONENTS_REGISTER_NODE(justina_navigation::FollowPersonServer)
