#!/usr/bin/env python3

# Copyright 2026 Fidel Martinez
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Wait until the controllers are active, then send a named pose to them.

The pose comes from a YAML file (see config/poses.yaml).
Exit code is 0 when every controller reached its goal, 1 otherwise.
"""

import sys
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml


class PoseSender(Node):

    def __init__(self):
        super().__init__('go_to_pose')

        self.declare_parameter('pose_file', '')
        self.declare_parameter('pose', 'ready')
        self.declare_parameter('duration', 5.0)
        self.declare_parameter('startup_delay', 3.0)
        self.declare_parameter('timeout', 90.0)

    def load_pose(self):
        path = self.get_parameter('pose_file').value
        name = self.get_parameter('pose').value

        with open(path) as file:
            poses = yaml.safe_load(file)

        if name not in poses:
            raise KeyError(f"pose '{name}' not in {path}; available: {sorted(poses)}")

        return poses[name]

    def wait_for_active(self, controllers, timeout):
        client = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(ListControllers.Request())

                rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

                if future.done():
                    response = future.result()

                    if response is not None:
                        active = {
                            c.name for c in response.controller if c.state == 'active'
                        }

                        if set(controllers) <= active:
                            return True

            time.sleep(0.5)

        return False

    def send(self, controller, targets, duration):

        client = ActionClient(
            self, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory'
        )

        timeout = self.get_parameter('timeout').value

        if not client.wait_for_server(timeout_sec=timeout):
            self.get_logger().error(f'{controller}: action server not available')
            return None

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = list(targets)

        point = JointTrajectoryPoint(positions=[float(v) for v in targets.values()])

        seconds = int(duration)

        point.time_from_start = Duration(
            sec=seconds, nanosec=int((duration - seconds) * 1e9)
        )

        goal.trajectory.points = [point]

        return client.send_goal_async(goal)

    def run(self):

        pose = self.load_pose()

        duration = self.get_parameter('duration').value

        timeout = self.get_parameter('timeout').value

        # Wait until all controllers are active.
        if not self.wait_for_active(pose, timeout):
            self.get_logger().error('Controllers did not become active in time')
            return False

        # Additional startup delay.
        time.sleep(self.get_parameter('startup_delay').value)

        # Send trajectory goals to all controllers.
        pending = {
            name: self.send(name, targets, duration) for name, targets in pose.items()
        }

        results = {}

        # Wait for goal acceptance.
        for name, goal_future in pending.items():
            if goal_future is None:
                return False

            rclpy.spin_until_future_complete(self, goal_future)

            handle = goal_future.result()

            if handle is None:
                self.get_logger().error(f'{name}: empty goal response')
                return False

            if not handle.accepted:
                self.get_logger().error(f'{name}: goal rejected')
                return False

            results[name] = handle.get_result_async()

        # Wait for trajectory execution results.
        ok = True

        for name, result_future in results.items():
            rclpy.spin_until_future_complete(self, result_future)

            response = result_future.result()

            if response is None:
                self.get_logger().error(f'{name}: empty result response')
                ok = False
                continue

            code = response.result.error_code

            if code != FollowJointTrajectory.Result.SUCCESSFUL:
                self.get_logger().error(f'{name}: failed with error_code {code}')
                ok = False

        if ok:
            self.get_logger().info(f"Pose '{self.get_parameter('pose').value}' reached")

        return ok


def main():

    rclpy.init()

    node = PoseSender()

    try:
        ok = node.run()

    except (KeyError, OSError) as error:
        node.get_logger().error(str(error))
        ok = False

    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
