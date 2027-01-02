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

#include "justina_manipulation/arm_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>

#include "moveit_msgs/msg/robot_state.hpp"
#include "rclcpp/duration.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;
using moveit_msgs::msg::MoveItErrorCodes;
using moveit_msgs::msg::RobotTrajectory;

constexpr double kJointTolerance{0.0001};  // rad or m, of the plan and not of the motors
constexpr int kPlansToCompare{4};           // MoveIt keeps the shortest
constexpr int kPlanAttempts{5};
constexpr double kLineStep{0.01};          // m between the points of a straight motion
constexpr double kMaxJointJump{0.5};       // rad between two of them
constexpr double kWholeLine{0.99};         // of its length
constexpr std::size_t kPointsToCheck{20};   // of a motion along with the torso
constexpr double kTorsoSpeed{0.025};        // m/s, and m/s^2: those of joint_limits.yaml
constexpr double kTorsoAcceleration{0.1};
constexpr double kTorsoStep{0.1};           // s between the points of its motion
constexpr double kHandSpeed{0.05};          // m/s in a straight line along with the torso
constexpr double kMaxStepJump{0.2};         // rad between two points of that line
constexpr int kTriesPerPoint{3};            // the solver is random, and sometimes runs out of time

/// The torso from one height to another, as fast as it goes or slower.
[[nodiscard]] RobotTrajectory torsoMotion(double from, double to, double maxSpeed = kTorsoSpeed)
{
  const double distance = std::abs(to - from);
  const double ramp =
    std::min(maxSpeed / kTorsoAcceleration, std::sqrt(distance / kTorsoAcceleration));
  const double speed = kTorsoAcceleration * ramp;
  const double total = distance / speed + ramp;
  const int steps = static_cast<int>(std::ceil(total / kTorsoStep));

  RobotTrajectory trajectory;
  for (int i = 0; i <= steps; ++i) {
    const double time = total * i / steps;
    const double left = total - time;
    double way = speed * (time - 0.5 * ramp);
    if (time < ramp) {
      way = 0.5 * kTorsoAcceleration * time * time;
    } else if (left < ramp) {
      way = distance - 0.5 * kTorsoAcceleration * left * left;
    }
    auto & point = trajectory.joint_trajectory.points.emplace_back();
    point.time_from_start = rclcpp::Duration::from_seconds(time);
    point.positions = {std::lerp(from, to, way / distance)};
    point.velocities = {
      std::copysign(std::min(kTorsoAcceleration * std::min(time, left), speed), to - from)};
  }
  return trajectory;
}

/// The speeds of the arms halfway between the points before and after; the torso, the first
/// joint, has its own. At both ends everything is at rest.
void setArmSpeeds(RobotTrajectory & trajectory)
{
  auto & points = trajectory.joint_trajectory.points;
  for (std::size_t i = 1; i + 1 < points.size(); ++i) {
    const auto & before = points[i - 1];
    const auto & after = points[i + 1];
    const double time = (rclcpp::Duration{after.time_from_start} -
      rclcpp::Duration{before.time_from_start}).seconds();
    for (std::size_t joint = 1; joint < points[i].positions.size(); ++joint) {
      points[i].velocities[joint] = (after.positions[joint] - before.positions[joint]) / time;
    }
  }
}

/// The robot as it is now, but with those joints there.
[[nodiscard]] moveit_msgs::msg::RobotState makeState(const JointPositions & joints)
{
  moveit_msgs::msg::RobotState state;
  state.is_diff = true;
  for (const auto & [joint, position] : joints) {
    state.joint_state.name.push_back(joint);
    state.joint_state.position.push_back(position);
  }
  return state;
}

[[nodiscard]] JointPositions jointsOf(const RobotTrajectory & trajectory, std::size_t point)
{
  JointPositions joints;
  const auto & names = trajectory.joint_trajectory.joint_names;
  const auto & positions = trajectory.joint_trajectory.points.at(point).positions;
  for (std::size_t i = 0; i < names.size(); ++i) {
    joints[names[i]] = positions[i];
  }
  return joints;
}

[[nodiscard]] std::string groupOf(Side side)
{
  return "arm_" + toString(side);
}

/// The outcome of an Action of move_group.
template<class ActionT>
[[nodiscard]] ManipulationOutcome outcomeOf(const ActionAnswer<ActionT> & answer)
{
  switch (answer.status) {
    case CallStatus::Done:
      return toOutcome(answer.result->error_code);
    case CallStatus::Stopped:
      return makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
    case CallStatus::Rejected:
      return makeOutcome(ManipulationOutcome::PLAN_FAILED, "move_group rejected the motion");
    default:
      return makeOutcome(ManipulationOutcome::TIMEOUT, "the motion took too long");
  }
}

}  // namespace

ManipulationOutcome makeOutcome(std::uint8_t code, const std::string & message)
{
  ManipulationOutcome outcome;
  outcome.code = code;
  outcome.message = message;
  return outcome;
}

ManipulationOutcome toOutcome(const MoveItErrorCodes & error)
{
  switch (error.val) {
    case MoveItErrorCodes::SUCCESS:
      return makeOutcome(ManipulationOutcome::SUCCEEDED);
    case MoveItErrorCodes::NO_IK_SOLUTION:
      return makeOutcome(ManipulationOutcome::NO_IK, "the target is out of reach");
    case MoveItErrorCodes::START_STATE_IN_COLLISION:
      return makeOutcome(ManipulationOutcome::COLLISION, "the robot already touches something");
    case MoveItErrorCodes::GOAL_IN_COLLISION:
      return makeOutcome(ManipulationOutcome::COLLISION, "the target touches something");
    case MoveItErrorCodes::TIMED_OUT:
      return makeOutcome(ManipulationOutcome::TIMEOUT, "MoveIt ran out of time");
    case MoveItErrorCodes::PREEMPTED:
      return makeOutcome(ManipulationOutcome::PREEMPTED, "somebody else stopped the motion");
    case MoveItErrorCodes::CONTROL_FAILED:
      return makeOutcome(
        ManipulationOutcome::PLAN_FAILED, "the controllers did not follow the trajectory");
    default:
      return makeOutcome(
        ManipulationOutcome::PLAN_FAILED,
        "MoveIt error " + std::to_string(error.val) + ": " + error.message);
  }
}

RobotTrajectory reversed(RobotTrajectory trajectory)
{
  auto & points = trajectory.joint_trajectory.points;
  std::ranges::reverse(points);
  const rclcpp::Duration total{points.front().time_from_start};
  for (auto & point : points) {
    point.time_from_start = total - rclcpp::Duration{point.time_from_start};
    std::ranges::transform(point.velocities, point.velocities.begin(), std::negate{});
  }
  // MoveIt begins almost at rest, and the controllers want to end at 0.
  std::ranges::fill(points.back().velocities, 0.0);
  return trajectory;
}

RobotTrajectory alongTorso(
  const RobotTrajectory & torso, const JointPositions & start, const JointPositions & end,
  double armsFrom)
{
  RobotTrajectory trajectory;
  trajectory.joint_trajectory.header = torso.joint_trajectory.header;
  for (const auto & [joint, position] : end) {
    trajectory.joint_trajectory.joint_names.push_back(joint);
  }
  const double low = torso.joint_trajectory.points.front().positions.front();
  const double high = torso.joint_trajectory.points.back().positions.front();
  const double first = std::max(low, armsFrom);
  for (const auto & from : torso.joint_trajectory.points) {
    auto & point = trajectory.joint_trajectory.points.emplace_back();
    point.time_from_start = from.time_from_start;
    const double height = from.positions.front();
    const double speed = from.velocities.front();
    // From 0 to 1, starting and ending at rest.
    const double way = std::clamp((height - first) / (high - first), 0.0, 1.0);
    const double fraction = way * way * (3.0 - 2.0 * way);
    const double fractionSpeed = 6.0 * way * (1.0 - way) * speed / (high - first);
    for (const auto & [joint, position] : end) {
      const bool isTorso = joint == kTorsoJoint;
      point.positions.push_back(
        isTorso ? height : std::lerp(start.at(joint), position, fraction));
      point.velocities.push_back(
        isTorso ? speed : (position - start.at(joint)) * fractionSpeed);
    }
  }
  return trajectory;
}

JointPositions lastPoint(const RobotTrajectory & trajectory)
{
  return jointsOf(trajectory, trajectory.joint_trajectory.points.size() - 1);
}

ArmController::ArmController(rclcpp_lifecycle::LifecycleNode & node, ArmConfig config)
: m_config{config},
  m_clock{node.get_clock()},
  m_callbackGroup{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)},
  m_moveGroup{rclcpp_action::create_client<MoveGroup>(&node, "move_action", m_callbackGroup)},
  m_execute{rclcpp_action::create_client<ExecuteTrajectory>(
      &node, "execute_trajectory", m_callbackGroup)},
  m_fk{node.create_client<GetPositionFK>("compute_fk", rclcpp::ServicesQoS{}, m_callbackGroup)},
  m_ik{node.create_client<GetPositionIK>("compute_ik", rclcpp::ServicesQoS{}, m_callbackGroup)},
  m_linePlanner{node.create_client<GetCartesianPath>(
      "compute_cartesian_path", rclcpp::ServicesQoS{}, m_callbackGroup)},
  m_validity{node.create_client<GetStateValidity>(
      "check_state_validity", rclcpp::ServicesQoS{}, m_callbackGroup)}
{
}

bool ArmController::waitForMoveIt(std::chrono::duration<double> timeout) const
{
  return m_moveGroup->wait_for_action_server(timeout);
}

ManipulationOutcome ArmController::moveTo(
  const JointTarget & target, const ShouldStop & shouldStop, double speed)
{
  return move(makeGoal(target, speed), shouldStop);
}

ManipulationOutcome ArmController::moveDirectly(
  const JointTarget & target, const ShouldStop & shouldStop, double speed)
{
  return move(makeDirectGoal(target, speed), shouldStop);
}

ManipulationOutcome ArmController::moveWithTorso(
  const JointPositions & start, const JointTarget & target, const ShouldStop & shouldStop,
  double armsFrom)
{
  // Pilz gives every joint of a group the limits of the slowest one, so with the torso
  // the arms would take a minute. Here they follow it.
  const auto trajectory = alongTorso(
    torsoMotion(start.at(kTorsoJoint), target.positions.at(kTorsoJoint)), start,
    target.positions, armsFrom);
  if (const auto contact = findContact(target.group, trajectory)) {
    return makeOutcome(ManipulationOutcome::PLAN_FAILED, *contact);
  }
  return execute(trajectory, shouldStop);
}

bool ArmController::canMoveWithTorso(const JointPositions & start, const JointTarget & target)
{
  const auto torso = torsoMotion(start.at(kTorsoJoint), target.positions.at(kTorsoJoint));
  const auto contact = findContact(target.group, alongTorso(torso, start, target.positions, 0.0));
  if (contact) {
    RCLCPP_INFO(rclcpp::get_logger("manipulation"), "with the torso moving, %s", contact->c_str());
  }
  return !contact;
}

std::optional<std::string> ArmController::findContact(
  const std::string & group, const RobotTrajectory & trajectory)
{
  const auto last = trajectory.joint_trajectory.points.size() - 1;
  for (std::size_t i = 0; i <= kPointsToCheck; ++i) {
    if (const auto contact =
      findContact({group, jointsOf(trajectory, i * last / kPointsToCheck)}))
    {
      return contact;
    }
  }
  return std::nullopt;
}

std::optional<std::string> ArmController::findContact(const JointTarget & target)
{
  auto request = std::make_shared<GetStateValidity::Request>();
  request->group_name = target.group;
  request->robot_state = makeState(target.positions);
  const auto response = callService(*m_validity, request, *m_clock);
  if (!response) {
    return "MoveIt does not answer";
  }
  if (response->valid) {
    return std::nullopt;
  }
  if (response->contacts.empty()) {
    return "the way is not valid";
  }
  const auto & contact = response->contacts.front();
  return contact.contact_body_1 + " would touch " + contact.contact_body_2;
}

bool ArmController::canMove(
  const JointPositions & start, const JointTarget & target, bool isDirect)
{
  auto goal = isDirect ? makeDirectGoal(target, 1.0) : makeGoal(target, 1.0);
  goal.request.start_state = makeState(start);
  goal.planning_options.plan_only = true;
  return move(goal, neverStop).code == ManipulationOutcome::SUCCEEDED;
}

ManipulationOutcome ArmController::move(
  const MoveGroup::Goal & goal, const ShouldStop & shouldStop)
{
  return outcomeOf(callAction(*m_moveGroup, goal, *m_clock, m_config.motionTimeout, shouldStop));
}

ManipulationOutcome ArmController::execute(
  const RobotTrajectory & trajectory, const ShouldStop & shouldStop)
{
  ExecuteTrajectory::Goal goal;
  goal.trajectory = trajectory;
  return outcomeOf(callAction(*m_execute, goal, *m_clock, m_config.motionTimeout, shouldStop));
}

std::optional<JointPositions> ArmController::solveIk(
  Side side, const Eigen::Isometry3d & pose, const JointPositions & seed, bool avoidCollisions)
{
  auto request = std::make_shared<GetPositionIK::Request>();
  auto & ik = request->ik_request;
  ik.group_name = groupOf(side);
  ik.robot_state = makeState(seed);
  ik.avoid_collisions = avoidCollisions;
  ik.pose_stamped.header.frame_id = kBaseFrame;
  ik.pose_stamped.pose = tf2::toMsg(pose);
  const auto response = callService(*m_ik, request, *m_clock);
  if (!response || response->error_code.val != MoveItErrorCodes::SUCCESS) {
    return std::nullopt;
  }

  // The answer has every joint of the robot.
  JointPositions joints;
  const auto & solution = response->solution.joint_state;
  for (std::size_t i = 0; i < solution.name.size(); ++i) {
    if (solution.name[i].starts_with(ik.group_name)) {
      joints[solution.name[i]] = solution.position[i];
    }
  }
  return joints;
}

std::optional<JointPositions> ArmController::solveIkNear(
  Side side, const Eigen::Isometry3d & pose, const JointPositions & seed)
{
  for (int i = 0; i < kTriesPerPoint; ++i) {
    auto joints = solveIk(side, pose, seed, false);
    if (joints && std::ranges::all_of(
        *joints, [&seed](const auto & joint) {
          return std::abs(joint.second - seed.at(joint.first)) < kMaxStepJump;
        }))
    {
      return joints;
    }
  }
  return std::nullopt;
}

std::optional<RobotTrajectory> ArmController::planLine(
  Side side, const JointPositions & start, const Eigen::Isometry3d & end, bool avoidCollisions)
{
  auto request = std::make_shared<GetCartesianPath::Request>();
  request->header.frame_id = kBaseFrame;
  request->start_state = makeState(start);
  request->group_name = groupOf(side);
  request->link_name = graspingFrame(side);
  request->waypoints = {tf2::toMsg(end)};
  request->max_step = kLineStep;
  request->revolute_jump_threshold = kMaxJointJump;
  request->avoid_collisions = avoidCollisions;
  request->max_velocity_scaling_factor = m_config.velocityScaling;
  request->max_acceleration_scaling_factor = 1.0;
  const auto response = callService(*m_linePlanner, request, *m_clock);
  if (!response || response->fraction < kWholeLine) {
    return std::nullopt;
  }
  return response->solution;
}

std::optional<Eigen::Isometry3d> ArmController::handAt(Side side, const JointPositions & joints)
{
  auto request = std::make_shared<GetPositionFK::Request>();
  request->header.frame_id = kBaseFrame;
  request->fk_link_names = {graspingFrame(side)};
  request->robot_state = makeState(joints);
  const auto response = callService(*m_fk, request, *m_clock);
  if (!response || response->pose_stamped.empty()) {
    return std::nullopt;
  }
  Eigen::Isometry3d hand;
  tf2::fromMsg(response->pose_stamped.front().pose, hand);
  return hand;
}

std::optional<RobotTrajectory> ArmController::planLineWithTorso(
  Side side, const JointPositions & start, const Eigen::Isometry3d & end, double torso)
{
  const auto hand = handAt(side, start);
  if (!hand) {
    return std::nullopt;
  }
  const Eigen::Vector3d way = end.translation() - hand->translation();
  const Eigen::Quaterniond startTurn{hand->linear()};
  const Eigen::Quaterniond endTurn{end.linear()};
  const double from = start.at(kTorsoJoint);
  const double rise = torso - from;
  auto trajectory =
    torsoMotion(from, torso, std::min(kTorsoSpeed, kHandSpeed * std::abs(rise) / way.norm()));
  auto & motion = trajectory.joint_trajectory;
  motion.joint_names = {kTorsoJoint};

  auto joints = start;
  for (auto & point : motion.points) {
    // Close to the body the elbow is as closed as it goes: there the hand can only be low, so
    // the torso goes up before the hand comes, and down after it leaves.
    const double torsoWay = (point.positions.front() - from) / rise;
    const double fraction =
      rise > 0.0 ? torsoWay * torsoWay : 1.0 - (1.0 - torsoWay) * (1.0 - torsoWay);
    Eigen::Isometry3d pose{startTurn.slerp(fraction, endTurn)};
    pose.pretranslate(hand->translation() + fraction * way);
    joints[kTorsoJoint] = point.positions.front();
    const auto arm = solveIkNear(side, pose, joints);
    if (!arm) {
      return std::nullopt;
    }
    for (const auto & [joint, position] : *arm) {
      point.positions.push_back(position);
      joints[joint] = position;
    }
    point.velocities.resize(point.positions.size());
    if (motion.joint_names.size() == 1) {
      for (const auto & [joint, position] : *arm) {
        motion.joint_names.push_back(joint);
      }
    }
  }
  setArmSpeeds(trajectory);
  if (const auto contact = findContact(kUpperBody, trajectory)) {
    RCLCPP_INFO(rclcpp::get_logger("manipulation"), "in a straight line, %s", contact->c_str());
    return std::nullopt;
  }
  return trajectory;
}

ArmController::MoveGroup::Goal ArmController::makeGoal(
  const JointTarget & target, double speed) const
{
  moveit_msgs::msg::Constraints constraints;
  for (const auto & [joint, position] : target.positions) {
    auto & constraint = constraints.joint_constraints.emplace_back();
    constraint.joint_name = joint;
    constraint.position = position;
    constraint.tolerance_above = kJointTolerance;
    constraint.tolerance_below = kJointTolerance;
    constraint.weight = 1.0;
  }

  MoveGroup::Goal goal;
  goal.request.group_name = target.group;
  goal.request.goal_constraints = {constraints};
  goal.request.num_planning_attempts = kPlansToCompare;
  goal.request.allowed_planning_time = m_config.planningTime;
  goal.request.max_velocity_scaling_factor = speed * m_config.velocityScaling;
  goal.request.max_acceleration_scaling_factor = speed;
  // The corners of a plan are rounded at the end and may touch something:
  // then plan again.
  goal.planning_options.replan = true;
  goal.planning_options.replan_attempts = kPlanAttempts;
  // Empty differences: start from where the robot is, in the scene as it is.
  goal.request.start_state.is_diff = true;
  goal.planning_options.planning_scene_diff.is_diff = true;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
  return goal;
}

ArmController::MoveGroup::Goal ArmController::makeDirectGoal(
  const JointTarget & target, double speed) const
{
  auto goal = makeGoal(target, speed);
  goal.request.pipeline_id = "pilz_industrial_motion_planner";
  goal.request.planner_id = "PTP";
  goal.request.num_planning_attempts = 1;
  goal.planning_options.replan = false;
  return goal;
}

}  // namespace justina_manipulation
