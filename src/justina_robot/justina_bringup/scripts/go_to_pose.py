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
from rclpy.task import Future
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

# Once a controller is active its action server is up almost at once.
SERVER_TIMEOUT = 5.0
# Extra seconds a trajectory may take beyond its own duration.
RESULT_MARGIN = 5.0

# Maps controller name -> {joint name: target position}.
Pose = dict[str, dict[str, float]]


class PoseSender(Node):

    def __init__(self) -> None:
        super().__init__('go_to_pose')

        self.declare_parameter('pose_file', '')
        self.declare_parameter('pose', 'ready')
        self.declare_parameter('duration', 10.0)
        self.declare_parameter('startup_delay', 3.0)
        self.declare_parameter('timeout', 90.0)

    def load_pose(self) -> Pose:
        path = self.get_parameter('pose_file').value
        name = self.get_parameter('pose').value

        with open(path) as file:
            poses = yaml.safe_load(file)

        if name not in poses:
            raise KeyError(f"pose '{name}' not in {path}; available: {sorted(poses)}")

        return poses[name]

    def wait_for_active(self, controllers: list[str], timeout: float) -> bool:
        client = self.create_client(ListControllers, '/controller_manager/list_controllers')
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(ListControllers.Request())
                response = self.wait_for(future, timeout=2.0)

                if response is not None:
                    active = {c.name for c in response.controller if c.state == 'active'}
                    if set(controllers) <= active:
                        return True

            time.sleep(0.5)

        return False

    def wait_for(self, future: Future, timeout: float):
        """Spin until the future is done; return its result, or None on timeout."""
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def send(self, controller: str, targets: dict[str, float], duration: float) -> Future | None:
        client = ActionClient(
            self, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory')

        if not client.wait_for_server(timeout_sec=SERVER_TIMEOUT):
            self.get_logger().error(f'{controller}: action server not available')
            return None

        seconds = int(duration)
        point = JointTrajectoryPoint(
            positions=[float(value) for value in targets.values()],
            time_from_start=Duration(sec=seconds, nanosec=int((duration - seconds) * 1e9)),
        )

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(targets)
        goal.trajectory.points = [point]

        return client.send_goal_async(goal)

    def run(self) -> bool:
        pose = self.load_pose()
        duration = self.get_parameter('duration').value

        if not self.wait_for_active(list(pose), self.get_parameter('timeout').value):
            self.get_logger().error('Controllers did not become active in time')
            return False

        # Lets the simulated joints settle before the first command.
        time.sleep(self.get_parameter('startup_delay').value)

        # Send every goal first, so all controllers move at the same time.
        pending = {name: self.send(name, targets, duration) for name, targets in pose.items()}

        results = {}
        for name, goal_future in pending.items():
            if goal_future is None:
                return False

            handle = self.wait_for(goal_future, timeout=SERVER_TIMEOUT)
            if handle is None or not handle.accepted:
                self.get_logger().error(f'{name}: goal not accepted')
                return False

            results[name] = handle.get_result_async()

        ok = True
        for name, result_future in results.items():
            response = self.wait_for(result_future, timeout=duration + RESULT_MARGIN)

            if response is None:
                self.get_logger().error(f'{name}: no result after {duration + RESULT_MARGIN} s')
                ok = False
            elif response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                self.get_logger().error(
                    f'{name}: failed with error_code {response.result.error_code}')
                ok = False

        if ok:
            self.get_logger().info(f"Pose '{self.get_parameter('pose').value}' reached")

        return ok


def main() -> None:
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
