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

#ifndef JUSTINA_NAVIGATION__FOLLOW_PERSON_SERVER_HPP_
#define JUSTINA_NAVIGATION__FOLLOW_PERSON_SERVER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_interfaces/action/follow_person.hpp"
#include "justina_interfaces/msg/person_array.hpp"
#include "justina_navigation/follow_goal.hpp"
#include "justina_navigation/target_tracker.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_costmap_around_pose.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace justina_navigation
{

/// The FollowPerson Skill (/navigation/follow_person): drives behind a person
/// until it is canceled or the person is lost.
///
/// It does not see people or drive by itself. TargetTracker tells who the person is
/// in /perception/people, follow_goal where to stand, and Nav2 goes there; when the
/// person walks, a new Goal of Nav2 replaces the one before without stopping. Its tree
/// (follow_tree) has no turns nor steps back, which would lose the person.
///
/// The camera marks the person in the costmaps and does not look back there, so the
/// marks would close the way that the person has just walked: the Skill clears it.
///
/// Out of sight, the robot goes to where the person was last and waits there for
/// lost_timeout_s. It never moves the head: that is up to the Task, with the feedback.
///
/// It lives in the navigation container, always active, and costs nothing without a
/// Goal. Everything runs in one thread, without locks.
class FollowPersonServer : public nav2::LifecycleNode
{
public:
  explicit FollowPersonServer(const rclcpp::NodeOptions & options);

protected:
  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

private:
  using FollowPerson = justina_interfaces::action::FollowPerson;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPerson>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using NavigationHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using ClearCostmap = nav2_msgs::srv::ClearCostmapAroundPose;
  using PersonArray = justina_interfaces::msg::PersonArray;

  [[nodiscard]] rclcpp_action::GoalResponse onGoal(const FollowPerson::Goal & goal) const;
  void onAccepted(std::shared_ptr<GoalHandle> goal);
  void onPeople(const PersonArray & people);

  void tick();
  void publishFeedback(const Position & robot, std::uint8_t state);
  /// Ends the Goal and stops the robot. It has the last pose of the person.
  [[nodiscard]] std::shared_ptr<FollowPerson::Result> finish(std::uint8_t code);

  [[nodiscard]] std::optional<Position> robotPosition() const;
  [[nodiscard]] geometry_msgs::msg::PoseStamped toPose(const FollowGoal & goal) const;
  void driveTo(const FollowGoal & goal);
  void onNavigationEnd(rclcpp_action::ResultCode code);
  void stopDriving();
  void clearTrail();
  void clearAround(const Position & place);

  double m_followDistance{0.0};
  rclcpp::Duration m_lostTimeout{0, 0};

  std::shared_ptr<GoalHandle> m_goal;  // null: nobody to follow
  std::optional<TargetTracker> m_tracker;
  rclcpp::Time m_lastSeen;
  rclcpp::Time m_searchStart;  // nobody in sight and nowhere to go since then

  std::shared_ptr<NavigationHandle> m_navigation;  // null until Nav2 accepts the Goal
  std::uint64_t m_navigationId{0};  // of the last Goal sent; the answers to others do not count
  std::optional<FollowGoal> m_destination;  // of the last Goal sent
  bool m_isDriving{false};
  bool m_hasNavigationFailed{false};

  std::optional<Position> m_lastCleared;  // place on the way of the person

  std::unique_ptr<tf2_ros::Buffer> m_tf;
  std::unique_ptr<tf2_ros::TransformListener> m_tfListener;
  nav2::ActionClient<NavigateToPose>::SharedPtr m_navigator;
  std::vector<nav2::ServiceClient<ClearCostmap>::SharedPtr> m_costmaps;
  rclcpp_action::Server<FollowPerson>::SharedPtr m_server;
  rclcpp::Subscription<PersonArray>::SharedPtr m_peopleSubscription;  // only with a Goal
  rclcpp::TimerBase::SharedPtr m_timer;  // only with a Goal
  bool m_isActive{false};
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__FOLLOW_PERSON_SERVER_HPP_
