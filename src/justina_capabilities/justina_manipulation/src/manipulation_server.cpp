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

#include "justina_manipulation/manipulation_server.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <exception>
#include <iterator>
#include <stdexcept>
#include <thread>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::Arm;
using justina_interfaces::msg::ManipulationOutcome;
using namespace std::chrono_literals;

constexpr std::array kSides{Side::Left, Side::Right};
constexpr auto kStatusPeriod = 200ms;
constexpr auto kTransformTimeout = 1s;
constexpr auto kStillPeriod = 20ms;
constexpr auto kStillTime = 100ms;  // MoveIt sees the joints a little later
constexpr auto kStillTimeout = 1s;  // what the controllers take to settle
constexpr double kFarForTheTorso{0.09};  // m: 4 s, enough for the arms to go slowly
constexpr double kArmsClearBase{0.10};   // m of the torso, for the arms to begin to come in

[[nodiscard]] double getPositive(
  const rclcpp_lifecycle::LifecycleNode & node, const std::string & name)
{
  const double value = node.get_parameter(name).as_double();
  if (!(value > 0.0)) {
    throw std::invalid_argument{name + " must be positive"};
  }
  return value;
}

[[nodiscard]] Side toSide(const Arm & arm)
{
  switch (arm.value) {
    case Arm::LEFT:
      return Side::Left;
    case Arm::RIGHT:
      return Side::Right;
    default:
      return Side::Both;
  }
}

/// The left one if the Goal does not say: the right one points at things.
[[nodiscard]] Side handoverSide(const Arm & arm)
{
  return arm.value == Arm::RIGHT ? Side::Right : Side::Left;
}

}  // namespace

ManipulationServer::ManipulationServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode{"manipulation", options}
{
  declare_parameter("poses_file", "");
  declare_parameter("planning_time_s", 2.0);
  declare_parameter("velocity_scaling", 1.0);
  declare_parameter("motion_timeout_s", 40.0);
  declare_parameter("move_group_timeout_s", 30.0);

  const ManipulationConfig defaults;
  declare_parameter("close_route", defaults.closeRoute);
  declare_parameter("open_route", defaults.openRoute);
  declare_parameter("carry_speed", defaults.carrySpeed);
  declare_parameter("approach_m", defaults.approach);
  declare_parameter("lift_m", defaults.lift);
  declare_parameter("drop_m", defaults.drop);
  declare_parameter("grasp_tries", defaults.graspTries);
  declare_parameter("closed_angle", defaults.closedAngle);
  declare_parameter("handover_timeout_s", defaults.handoverTimeout);
  declare_parameter("close_delay_s", defaults.closeDelay);
  declare_parameter("max_width_m", defaults.grasp.maxWidth);
  declare_parameter("finger_room_m", defaults.grasp.fingerRoom);
  declare_parameter("tall_height_m", defaults.grasp.tallHeight);
  declare_parameter("hold_height_m", defaults.grasp.holdHeight);
}

ManipulationConfig ManipulationServer::readConfig() const
{
  ManipulationConfig config{
    .closeRoute = get_parameter("close_route").as_string_array(),
    .openRoute = get_parameter("open_route").as_string_array(),
    .carrySpeed = getPositive(*this, "carry_speed"),
    .approach = getPositive(*this, "approach_m"),
    .lift = getPositive(*this, "lift_m"),
    .drop = getPositive(*this, "drop_m"),
    .graspTries = static_cast<int>(get_parameter("grasp_tries").as_int()),
    .closedAngle = getPositive(*this, "closed_angle"),
    .handoverTimeout = getPositive(*this, "handover_timeout_s"),
    .closeDelay = getPositive(*this, "close_delay_s"),
    .grasp = {
      .maxWidth = getPositive(*this, "max_width_m"),
      .fingerRoom = getPositive(*this, "finger_room_m"),
      .tallHeight = getPositive(*this, "tall_height_m"),
      .holdHeight = getPositive(*this, "hold_height_m")}};
  if (config.closeRoute.empty() || config.openRoute.empty()) {
    throw std::invalid_argument{"close_route and open_route need at least one pose"};
  }
  if (config.carrySpeed > 1.0) {
    throw std::invalid_argument{"carry_speed must be at most 1"};
  }
  if (config.graspTries < 1) {
    throw std::invalid_argument{"grasp_tries must be at least 1"};
  }
  return config;
}

ManipulationServer::CallbackReturn ManipulationServer::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  try {
    m_poses.emplace(get_parameter("poses_file").as_string());
    m_config = readConfig();
    std::vector<std::string> needed{kFoldedPose};
    std::ranges::copy(m_config.closeRoute, std::back_inserter(needed));
    std::ranges::copy(m_config.openRoute, std::back_inserter(needed));
    for (const Side side : kSides) {
      for (const std::string & pose : needed) {
        if (!m_poses->find(pose, side)) {
          throw std::runtime_error{"Pick and Place need the pose " + pose + " in poses.yaml"};
        }
      }
    }
    m_arms = std::make_unique<ArmController>(
      *this, ArmConfig{
        .planningTime = getPositive(*this, "planning_time_s"),
        .velocityScaling = getPositive(*this, "velocity_scaling"),
        .motionTimeout = std::chrono::duration<double>{getPositive(*this, "motion_timeout_s")}});
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "cannot configure: %s", error.what());
    release();
    return CallbackReturn::FAILURE;
  }
  m_grippers = std::make_unique<GripperController>(*this);
  m_scene = std::make_unique<SceneEditor>(*this);
  m_pick = std::make_unique<Pick>(*m_arms, *m_grippers, *m_scene, *m_poses, m_config);
  m_place = std::make_unique<Place>(*m_arms, *m_grippers, *m_scene, *m_poses, m_config);
  m_joints = std::make_unique<JointReader>(*this);
  m_tfBuffer = std::make_unique<tf2_ros::Buffer>(get_clock());
  m_tfListener = std::make_unique<tf2_ros::TransformListener>(*m_tfBuffer);
  m_handover = std::make_unique<Handover>(
    *this, *m_tfBuffer, *m_arms, *m_grippers, *m_scene, *m_poses, m_config);
  m_statusPublisher =
    rclcpp::create_publisher<Status>(*this, "~/status", rclcpp::QoS{1}.transient_local());

  m_moveServer =
    serve<MoveToNamedPose>("~/move_to_named_pose", &ManipulationServer::moveToNamedPose);
  m_pickServer = serve<PickAction>("~/pick", &ManipulationServer::pick);
  m_placeServer = serve<PlaceAction>("~/place", &ManipulationServer::place);
  m_handoverServer = serve<HandoverAction>("~/handover", &ManipulationServer::handover);
  return CallbackReturn::SUCCESS;
}

ManipulationServer::CallbackReturn ManipulationServer::on_activate(
  const rclcpp_lifecycle::State & state)
{
  const std::chrono::duration<double> timeout{get_parameter("move_group_timeout_s").as_double()};
  if (!m_arms->waitForMoveIt(timeout)) {
    RCLCPP_ERROR(get_logger(), "move_group is not running (justina_moveit_config)");
    return CallbackReturn::FAILURE;
  }
  m_isActive = true;
  m_statusTimer = create_wall_timer(kStatusPeriod, [this] {checkGrippers();});
  publishStatus();
  return LifecycleNode::on_activate(state);
}

ManipulationServer::CallbackReturn ManipulationServer::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  m_isActive = false;
  stopWorker();
  m_statusTimer.reset();
  return LifecycleNode::on_deactivate(state);
}

ManipulationServer::CallbackReturn ManipulationServer::on_cleanup(
  const rclcpp_lifecycle::State & /*state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

ManipulationServer::CallbackReturn ManipulationServer::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  m_isActive = false;
  stopWorker();
  m_statusTimer.reset();
  release();
  return CallbackReturn::SUCCESS;
}

void ManipulationServer::stopWorker()
{
  if (m_worker.joinable()) {
    m_worker.request_stop();
    m_worker.join();
  }
}

void ManipulationServer::release()
{
  m_moveServer.reset();
  m_pickServer.reset();
  m_placeServer.reset();
  m_handoverServer.reset();
  m_statusPublisher.reset();
  m_handover.reset();
  m_tfListener.reset();
  m_tfBuffer.reset();
  m_joints.reset();
  m_pick.reset();
  m_place.reset();
  m_scene.reset();
  m_grippers.reset();
  m_arms.reset();
  m_poses.reset();
}

template<class ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr ManipulationServer::serve(
  const std::string & name,
  Outcome (ManipulationServer::* work)(const GoalHandle<ActionT> &, const ShouldStop &))
{
  return rclcpp_action::create_server<ActionT>(
    this, name,
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal> goal) {
      if (!m_isActive) {
        RCLCPP_WARN(get_logger(), "Goal rejected: the Skill is not active");
        return rclcpp_action::GoalResponse::REJECT;
      }
      return isValid(*goal) ?
             rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
             rclcpp_action::GoalResponse::REJECT;
    },
    [](const GoalHandle<ActionT> &) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this, work](const GoalHandle<ActionT> & goal) {
      if (m_isBusy.exchange(true)) {
        auto result = std::make_shared<typename ActionT::Result>();
        result->outcome = makeOutcome(ManipulationOutcome::ARM_BUSY, "another motion is running");
        goal->succeed(result);  // an answer for the Task, not a failure of the Skill
        return;
      }
      m_worker = std::jthread{
        [this, work, goal](const std::stop_token & stop) {
          publishStatus();
          const auto shouldStop =
          [&goal, &stop] {return stop.stop_requested() || goal->is_canceling();};
          waitUntilStill(shouldStop);
          finish<ActionT>(goal, (this->*work)(goal, shouldStop), stop);
        }};
    });
}

template<class ActionT>
void ManipulationServer::finish(
  const GoalHandle<ActionT> & goal, const Outcome & outcome, const std::stop_token & stop)
{
  if (outcome.code != ManipulationOutcome::SUCCEEDED) {
    RCLCPP_WARN(get_logger(), "code %u: %s", outcome.code, outcome.message.c_str());
  }
  auto result = std::make_shared<typename ActionT::Result>();
  result->outcome = outcome;

  // Free before the result: whoever gets it may send the next Goal at once.
  // That Goal replaces this thread and asks it to stop, so look at stop first.
  const bool isDeactivating = stop.stop_requested();
  m_isBusy = false;
  publishStatus();
  if (goal->is_canceling()) {
    goal->canceled(result);
  } else if (isDeactivating) {
    goal->abort(result);
  } else {
    goal->succeed(result);
  }
}

bool ManipulationServer::isValid(const MoveToNamedPose::Goal & goal) const
{
  if (!m_poses->find(goal.name, toSide(goal.arm))) {
    RCLCPP_WARN(
      get_logger(), "Goal rejected: poses.yaml has no pose '%s' for that arm", goal.name.c_str());
    return false;
  }
  return true;
}

bool ManipulationServer::isValid(const PickAction::Goal & goal) const
{
  if (!goal.grasp_hint.empty()) {
    RCLCPP_WARN(
      get_logger(), "Goal rejected: Pick does not know '%s' yet", goal.grasp_hint.c_str());
    return false;
  }
  if (goal.arm.value == Arm::BOTH) {
    RCLCPP_WARN(get_logger(), "Goal rejected: Pick uses one arm");
    return false;
  }
  const auto & size = goal.object_size;
  if (!(size.x > 0.0 && size.y > 0.0 && size.z > 0.0)) {
    RCLCPP_WARN(get_logger(), "Goal rejected: the object has no size");
    return false;
  }
  return true;
}

bool ManipulationServer::isValid(const PlaceAction::Goal & goal) const
{
  if (goal.arm.value == Arm::BOTH) {
    RCLCPP_WARN(get_logger(), "Goal rejected: Place uses one arm");
    return false;
  }
  if (goal.placements.empty()) {
    RCLCPP_WARN(get_logger(), "Goal rejected: there is no place");
    return false;
  }
  return true;
}

bool ManipulationServer::isValid(const HandoverAction::Goal & goal) const
{
  if (goal.direction == HandoverAction::Goal::GIVE) {
    RCLCPP_WARN(get_logger(), "Goal rejected: Handover does not give anything yet");
    return false;
  }
  const Side side = handoverSide(goal.arm);
  if (!m_poses->find(kHandoverPose, side) || !m_poses->find(kDropPose, side)) {
    RCLCPP_WARN(
      get_logger(), "Goal rejected: poses.yaml does not have %s and %s for that arm",
      kHandoverPose, kDropPose);
    return false;
  }
  return true;
}

ManipulationOutcome ManipulationServer::moveToNamedPose(
  const GoalHandle<MoveToNamedPose> & goal, const ShouldStop & shouldStop)
{
  const auto & request = *goal->get_goal();
  const Side side = toSide(request.arm);
  const auto target = m_poses->find(request.name, side).value();
  const bool isCarrying = std::ranges::any_of(
    kSides, [this](Side arm) {return m_allocator.held(arm).has_value();});
  const auto hanging = std::ranges::find_if(
    kSides, [this](Side arm) {
      const auto held = m_allocator.held(arm);
      return held && held->isHanging;
    });
  auto outcome = makeOutcome(ManipulationOutcome::SUCCEEDED);
  if (!isCarrying || target.group != kUpperBody) {
    outcome = m_arms->moveTo(target, shouldStop);
  } else if (hanging != kSides.end()) {
    outcome = moveAround(*hanging, request.name, target, shouldStop);
  } else {
    outcome = carryTo(request.name, target, shouldStop);
  }
  if (isDone(outcome)) {
    // Pick or Place may have left a hand open where it could not fold.
    for (const Side arm : kSides) {
      if (!m_allocator.held(arm)) {
        m_grippers->rest(arm);
      }
    }
  }
  return outcome;
}

ManipulationOutcome ManipulationServer::moveAround(
  Side side, const std::string & pose, const JointTarget & target, const ShouldStop & shouldStop)
{
  const Side other = side == Side::Left ? Side::Right : Side::Left;
  const auto outcome = m_arms->moveTo(m_poses->find(pose, other).value(), shouldStop);
  if (!isDone(outcome)) {
    return outcome;
  }
  ArmMotions motions{*m_arms, *m_poses, m_config};
  return motions.moveTorso(target.positions.at(kTorsoJoint), shouldStop);
}

ManipulationOutcome ManipulationServer::carryTo(
  const std::string & pose, const JointTarget & target, const ShouldStop & shouldStop)
{
  const double torso = target.positions.at(kTorsoJoint);
  const double torsoNow = m_joints->position(kTorsoJoint).value_or(torso);
  auto outcome = makeOutcome(ManipulationOutcome::SUCCEEDED);
  if (torso - torsoNow > kFarForTheTorso) {
    JointPositions start;
    for (const auto & [joint, position] : target.positions) {
      start[joint] = m_joints->position(joint).value_or(position);
    }
    outcome = m_arms->moveWithTorso(start, target, shouldStop, kArmsClearBase);
    if (isDone(outcome) || outcome.code == ManipulationOutcome::PREEMPTED) {
      return outcome;
    }
    RCLCPP_WARN(
      get_logger(), "the torso goes before the arms: %s", outcome.message.c_str());
    outcome = makeOutcome(ManipulationOutcome::SUCCEEDED);
  }

  ArmMotions motions{*m_arms, *m_poses, m_config};
  // The arms move with the torso up: with it down they touch the base in carry.
  const bool isTorsoFirst = torso > torsoNow;
  if (isTorsoFirst) {
    outcome = motions.moveTorso(torso, shouldStop);
  }
  for (const Side side : kSides) {
    if (!isDone(outcome)) {
      return outcome;
    }
    if (!m_allocator.held(side)) {
      outcome = m_arms->moveTo(m_poses->find(pose, side).value(), shouldStop);
      continue;
    }
    outcome =
      motions.goAlong(
      {.poses = {pose}, .isDirect = true}, side, shouldStop, m_config.carrySpeed);
    if (outcome.code == ManipulationOutcome::PLAN_FAILED) {
      // Over a table, after a Pick that could not fold the arm.
      outcome = motions.goAlong(
        {.poses = {m_config.closeRoute.back(), pose}, .isDirect = true}, side, shouldStop,
        m_config.carrySpeed);
    }
  }
  return isTorsoFirst || !isDone(outcome) ? outcome : motions.moveTorso(torso, shouldStop);
}

ManipulationOutcome ManipulationServer::pick(
  const GoalHandle<PickAction> & goal, const ShouldStop & shouldStop)
{
  const auto & request = *goal->get_goal();
  const auto object = toBase(request.object_pose, request.object_size);
  const auto posture = readPosture();
  if (!object || !posture) {
    return makeOutcome(
      ManipulationOutcome::PLAN_FAILED, "no transform to the object or no joint states");
  }

  const auto onStep = [&goal](const std::string & step, Side side) {
      auto feedback = std::make_shared<PickAction::Feedback>();
      feedback->step = step;
      feedback->arm_used = toString(side) + "_arm";
      goal->publish_feedback(feedback);
    };
  std::optional<Side> taken;
  const auto onHeld = [this, &request, &taken](Side side, HeldObject object) {
      taken = side;
      object.id = request.object_id;
      m_allocator.hold(side, object);
      publishStatus();
    };
  const auto sides =
    m_allocator.freeArms(toSide(request.arm), object->pose.translation().y());
  const auto outcome = m_pick->run(
    *object, sides, *posture, request.may_open_arm, onStep, onHeld,
    shouldStop);
  if (taken && outcome.code == ManipulationOutcome::GRASP_FAILED) {
    m_allocator.release(*taken);  // it slipped on the way
    publishStatus();
  }
  return outcome;
}

ManipulationOutcome ManipulationServer::place(
  const GoalHandle<PlaceAction> & goal, const ShouldStop & shouldStop)
{
  const auto & request = *goal->get_goal();
  Side side = toSide(request.arm);
  if (side == Side::Both) {
    side = m_allocator.held(Side::Left) ? Side::Left : Side::Right;
  }
  const auto held = m_allocator.held(side);
  if (!held) {
    return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper holds nothing");
  }
  std::vector<Eigen::Vector3d> spots;
  for (const auto & placement : request.placements) {
    if (const auto spot = toBase(placement, geometry_msgs::msg::Vector3{})) {
      spots.push_back(spot->pose.translation());
    }
  }
  const auto posture = readPosture();
  if (spots.empty() || !posture) {
    return makeOutcome(
      ManipulationOutcome::PLAN_FAILED, "no transform to the place or no joint states");
  }

  const auto onReleased = [this, side] {
      m_allocator.release(side);
      publishStatus();
    };
  const auto onStep = [&goal](const std::string & step) {
      auto feedback = std::make_shared<PlaceAction::Feedback>();
      feedback->step = step;
      goal->publish_feedback(feedback);
    };
  auto outcome = m_place->run(
    *held, side, spots, *posture, onStep, onReleased, shouldStop);
  outcome.arm_used = toString(side) + "_arm";
  return outcome;
}

ManipulationOutcome ManipulationServer::handover(
  const GoalHandle<HandoverAction> & goal, const ShouldStop & shouldStop)
{
  const auto & request = *goal->get_goal();
  const Side side = handoverSide(request.arm);
  const bool isReceiving = request.direction == HandoverAction::Goal::RECEIVE;
  if (m_allocator.held(side).has_value() == isReceiving) {
    return makeOutcome(
      ManipulationOutcome::GRASP_FAILED,
      isReceiving ? "the gripper already holds something" : "the gripper holds nothing");
  }

  const auto onStep = [&goal](const std::string & step) {
      auto feedback = std::make_shared<HandoverAction::Feedback>();
      feedback->step = step;
      goal->publish_feedback(feedback);
    };
  const auto onHeld = [this, side](const HeldObject & bag) {
      m_allocator.hold(side, bag);
      publishStatus();
    };
  const auto onReleased = [this, side] {
      m_allocator.release(side);
      publishStatus();
    };
  auto outcome = makeOutcome(ManipulationOutcome::PLAN_FAILED);
  try {
    outcome = isReceiving ?
      m_handover->receive(side, onStep, onHeld, shouldStop) :
      m_handover->drop(side, onStep, onReleased, shouldStop);
  } catch (const tf2::TransformException & error) {
    outcome.message = error.what();
  }
  outcome.arm_used = toString(side) + "_arm";
  return outcome;
}

std::optional<Box> ManipulationServer::toBase(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Vector3 & size) const
{
  try {
    // Where the object is now: the robot may have moved since it saw it.
    auto latest = pose;
    latest.header.stamp = builtin_interfaces::msg::Time{};
    Box box;
    tf2::fromMsg(m_tfBuffer->transform(latest, kBaseFrame, kTransformTimeout).pose, box.pose);
    tf2::fromMsg(size, box.size);
    return box;
  } catch (const tf2::TransformException & error) {
    RCLCPP_ERROR(get_logger(), "%s", error.what());
    return std::nullopt;
  }
}

std::optional<RobotPosture> ManipulationServer::readPosture() const
{
  const auto torso = m_joints->position("torso_joint");
  if (!torso) {
    return std::nullopt;
  }
  RobotPosture posture{.torso = *torso, .shoulders = {}};
  try {
    for (const Side side : kSides) {
      const auto shoulder = m_tfBuffer->lookupTransform(
        kBaseFrame, "arm_" + toString(side) + "_1_link", tf2::TimePointZero, kTransformTimeout);
      posture.shoulders[side] = tf2::transformToEigen(shoulder).translation();
    }
  } catch (const tf2::TransformException & error) {
    RCLCPP_ERROR(get_logger(), "%s", error.what());
    return std::nullopt;
  }
  return posture;
}

void ManipulationServer::waitUntilStill(const ShouldStop & shouldStop) const
{
  const auto deadline = now() + rclcpp::Duration{kStillTimeout};
  while (!m_joints->areArmsStill(kStillTime) && !shouldStop() && now() < deadline) {
    std::this_thread::sleep_for(kStillPeriod);
  }
}

void ManipulationServer::checkGrippers()
{
  for (const Side side : kSides) {
    const auto held = m_allocator.held(side);
    const auto angle = m_joints->position(fingerJoint(side));
    if (held && angle && m_allocator.checkFingers(side, *angle, m_config.closedAngle)) {
      RCLCPP_WARN(
        get_logger(), "the %s gripper does not hold '%s' any more (fingers at %.2f rad)",
        toString(side).c_str(), held->id.c_str(), *angle);
      m_scene->remove(side);
      publishStatus();
    }
  }
}

void ManipulationServer::publishStatus()
{
  Status status;
  status.header.stamp = now();
  for (const Side side : kSides) {
    auto & arm = status.arms.emplace_back();
    arm.name = toString(side) + "_arm";
    arm.busy = m_isBusy;
    if (const auto held = m_allocator.held(side)) {
      arm.holding = held->id;
      // Without a stamp: it does not move with respect to the gripper.
      arm.holding_pose.header.frame_id = graspingFrame(side);
      arm.holding_pose.pose = tf2::toMsg(held->box.pose);
      tf2::toMsg(held->box.size, arm.holding_size);
    }
  }
  m_statusPublisher->publish(status);
}

}  // namespace justina_manipulation

RCLCPP_COMPONENTS_REGISTER_NODE(justina_manipulation::ManipulationServer)
