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
Walk a person along a route in Gazebo, for the Skills that follow somebody.

The person is a model with no joints: it slides along the route, facing where it goes.
It stands at the start until ~/walk is called; the next call takes it back. It does
not see the robot, nor wait for it.
"""

from collections.abc import Iterator
from dataclasses import dataclass
from itertools import pairwise
import math

from geometry_msgs.msg import Pose
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_srvs.srv import Trigger
import yaml

RATE_HZ = 20.0
TURN_SPEED = 3.0  # rad/s
# The front of the mesh of person_standing is -y.
MODEL_YAW = math.pi / 2.0


@dataclass(frozen=True, slots=True)
class Step:
    x: float
    y: float
    yaw: float


def walk(route: list[list[float]], speed: float, yaw: float) -> Iterator[Step]:
    """Yield where the person is every 1 / RATE_HZ seconds, turning at each corner."""
    for (x0, y0), (x1, y1) in pairwise(route):
        heading = math.atan2(y1 - y0, x1 - x0)
        turn = math.remainder(heading - yaw, math.tau)
        turns = math.ceil(abs(turn) / TURN_SPEED * RATE_HZ)
        for i in range(1, turns + 1):
            yield Step(x0, y0, yaw + turn * i / turns)
        yaw = heading
        steps = math.ceil(math.dist((x0, y0), (x1, y1)) / speed * RATE_HZ)
        for i in range(1, steps + 1):
            yield Step(x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps, yaw)


class PersonWalker(Node):

    def __init__(self) -> None:
        super().__init__('person')
        self.declare_parameter('routes_file', '')
        self.declare_parameter('world', 'biorobotics_lab')
        self.declare_parameter('speed', 0.4)
        world = self.get_parameter('world').value
        with open(self.get_parameter('routes_file').value) as file:
            self._route = yaml.safe_load(file)[world]
        self._yaw = 0.0
        self._steps: Iterator[Step] = iter(())
        self._set_pose = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.create_service(Trigger, '~/walk', self._on_walk)
        self.create_timer(1.0 / RATE_HZ, self._move)

    def _on_walk(self, _: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._steps = walk(self._route, self.get_parameter('speed').value, self._yaw)
        self._route = self._route[::-1]
        response.success = True
        return response

    def _move(self) -> None:
        step = next(self._steps, None)
        if step is None:
            return
        self._yaw = step.yaw
        pose = Pose()
        pose.position.x, pose.position.y = step.x, step.y
        pose.orientation.z = math.sin((step.yaw + MODEL_YAW) / 2.0)
        pose.orientation.w = math.cos((step.yaw + MODEL_YAW) / 2.0)
        self._set_pose.call_async(SetEntityPose.Request(
            entity=Entity(name='person', type=Entity.MODEL), pose=pose))


def main() -> None:
    rclpy.init()
    try:
        rclpy.spin(PersonWalker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
