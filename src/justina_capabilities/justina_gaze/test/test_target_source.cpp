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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "justina_gaze/target_source.hpp"

using geometry_msgs::msg::PointStamped;
using justina_gaze::GuideTarget;
using justina_gaze::Observations;
using justina_gaze::PanTilt;
using justina_gaze::PathTarget;
using justina_gaze::PersonTarget;
using justina_gaze::pointAlongPath;
using justina_gaze::ScanTarget;
using justina_gaze::TargetStatus;
using justina_gaze::TargetUpdate;

namespace
{

rclcpp::Time at(double seconds)
{
  return rclcpp::Time{0, 0, RCL_ROS_TIME} + rclcpp::Duration::from_seconds(seconds);
}

rclcpp::Duration lasting(double seconds)
{
  return rclcpp::Duration::from_seconds(seconds);
}

nav_msgs::msg::Path makePath(const std::vector<std::pair<double, double>> & points)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto & [x, y] : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    path.poses.push_back(pose);
  }
  return path;
}

geometry_msgs::msg::Point makePoint(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

justina_interfaces::msg::PersonArray::ConstSharedPtr seePerson(
  const rclcpp::Time & time, const std::string & id, double x)
{
  justina_interfaces::msg::PersonArray people;
  people.header.stamp = time;
  people.people.resize(1);
  people.people[0].track_id = 7;
  people.people[0].person_id = id;
  people.people[0].pose.header.frame_id = "map";
  people.people[0].head.x = x;
  return std::make_shared<const justina_interfaces::msg::PersonArray>(std::move(people));
}

PointStamped point(const TargetUpdate & update)
{
  return std::get<PointStamped>(update.target.value());
}

}  // namespace

TEST(PointAlongPath, FollowsTheCorner)
{
  const auto path = makePath({{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {1.0, 2.0}});
  const auto ahead = pointAlongPath(path, makePoint(0.1, 0.1), 1.5);
  ASSERT_TRUE(ahead);
  EXPECT_NEAR(ahead->x, 1.0, 1e-9);
  EXPECT_NEAR(ahead->y, 0.5, 1e-9);
}

TEST(PointAlongPath, GoesOnStraightPastTheEnd)
{
  // Nav2 may repeat the last pose with the final heading.
  const auto path = makePath({{0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}});
  const auto ahead = pointAlongPath(path, makePoint(1.0, 0.0), 1.5);
  ASSERT_TRUE(ahead);
  EXPECT_NEAR(ahead->x, 2.5, 1e-9);
}

TEST(PointAlongPath, IgnoresPathsWithoutDirectionOrFarAway)
{
  EXPECT_FALSE(pointAlongPath(makePath({}), makePoint(0.0, 0.0), 1.5));
  EXPECT_FALSE(pointAlongPath(makePath({{0.0, 0.0}}), makePoint(0.0, 0.0), 1.5));
  EXPECT_FALSE(pointAlongPath(makePath({{5.0, 0.0}, {6.0, 0.0}}), makePoint(0.0, 0.0), 1.5));
}

TEST(PathTarget, WithoutPlanLooksWhereTheBaseMoves)
{
  Observations observations;
  tf2_ros::Buffer tf{std::make_shared<rclcpp::Clock>()};
  PathTarget source{observations, tf, "base", 1.5};
  EXPECT_NEAR(point(source.update(at(0.0), false)).point.x, 1.5, 1e-9);  // still: to the front

  nav_msgs::msg::Odometry odometry;
  odometry.twist.twist.linear.y = -0.3;
  observations.odometry = std::make_shared<const nav_msgs::msg::Odometry>(odometry);
  const auto target = point(source.update(at(0.1), false));
  EXPECT_EQ(target.header.frame_id, "base");
  EXPECT_NEAR(target.point.x, 0.0, 1e-9);
  EXPECT_NEAR(target.point.y, -1.5, 1e-9);
}

TEST(PersonTarget, FollowsByPersonIdOrTrackId)
{
  Observations observations;
  observations.people = seePerson(at(0.0), "ana", 2.0);
  PersonTarget byName{observations, "ana", at(0.0), lasting(2.0)};
  PersonTarget byTrack{observations, "7", at(0.0), lasting(2.0)};
  EXPECT_DOUBLE_EQ(point(byName.update(at(0.1), false)).point.x, 2.0);
  EXPECT_DOUBLE_EQ(point(byTrack.update(at(0.1), false)).point.x, 2.0);
}

TEST(PersonTarget, KeepsTheLastPositionAndThenIsLost)
{
  Observations observations;
  observations.people = seePerson(at(1.0), "ana", 2.0);
  PersonTarget source{observations, "ana", at(0.0), lasting(2.0)};
  EXPECT_EQ(source.update(at(1.0), false).status, TargetStatus::Looking);

  observations.people = seePerson(at(2.0), "luis", 5.0);
  const auto unseen = source.update(at(2.0), false);
  EXPECT_EQ(unseen.status, TargetStatus::Looking);
  EXPECT_DOUBLE_EQ(point(unseen).point.x, 2.0);
  EXPECT_EQ(source.update(at(3.1), false).status, TargetStatus::Lost);
}

TEST(PersonTarget, IgnoresAnOldMessage)
{
  Observations observations;
  observations.people = seePerson(at(0.0), "ana", 2.0);
  PersonTarget source{observations, "ana", at(60.0), lasting(2.0)};
  EXPECT_FALSE(source.update(at(60.0), false).target);
  EXPECT_EQ(source.update(at(62.0), false).status, TargetStatus::Lost);
}

TEST(ScanTarget, SweepsOnceBetweenTheLimits)
{
  ScanTarget source{{.lower = {-1.0, -0.9}, .upper = {1.0, 0.5}}, -0.2};
  const auto pan = [](const TargetUpdate & update) {
      return std::get<PanTilt>(update.target.value()).pan;
    };
  EXPECT_DOUBLE_EQ(pan(source.update(at(0.0), false)), -1.0);
  const auto back = source.update(at(1.0), true);
  EXPECT_EQ(back.status, TargetStatus::Looking);
  EXPECT_DOUBLE_EQ(pan(back), 1.0);
  EXPECT_EQ(source.update(at(2.0), false).status, TargetStatus::Looking);
  EXPECT_EQ(source.update(at(3.0), true).status, TargetStatus::Reached);
}

TEST(GuideTarget, GlancesAtThePersonEveryPeriod)
{
  Observations observations;
  tf2_ros::Buffer tf{std::make_shared<rclcpp::Clock>()};
  GuideTarget source{
    PathTarget{observations, tf, "base", 1.5},
    PersonTarget{observations, "ana", at(0.0), lasting(2.0)}, at(0.0), lasting(3.0), lasting(0.5)};
  const auto frame = [&](double time, bool isOnTarget) {
      observations.people = seePerson(at(time), "ana", -2.0);
      return point(source.update(at(time), isOnTarget)).header.frame_id;
    };
  EXPECT_EQ(frame(1.0, true), "base");
  EXPECT_EQ(frame(3.0, true), "map");   // the glance starts
  EXPECT_EQ(frame(4.0, false), "map");  // the head is still turning
  EXPECT_EQ(frame(4.5, true), "map");   // it got there
  EXPECT_EQ(frame(5.1, true), "base");
  EXPECT_EQ(frame(7.0, true), "base");
  EXPECT_EQ(frame(8.1, true), "map");
}

TEST(GuideTarget, StaysOnThePathWithoutThePerson)
{
  Observations observations;
  tf2_ros::Buffer tf{std::make_shared<rclcpp::Clock>()};
  GuideTarget source{
    PathTarget{observations, tf, "base", 1.5},
    PersonTarget{observations, "ana", at(0.0), lasting(2.0)}, at(0.0), lasting(3.0), lasting(0.5)};
  const auto update = source.update(at(10.0), true);
  EXPECT_EQ(update.status, TargetStatus::Looking);
  EXPECT_EQ(point(update).header.frame_id, "base");
}
