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

"""Run the nodes of a Skill process."""

from collections.abc import Iterable

from rclpy.exceptions import InvalidHandle
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


def spin_skills(nodes: Iterable[Node]) -> None:
    """
    Spin the nodes in several threads until ROS shuts down.

    Several threads, so that a long goal does not block cancels, transitions
    or the other Skills.
    """
    executor = MultiThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    while True:
        try:
            executor.spin()
            return
        except (KeyboardInterrupt, ExternalShutdownException):
            return
        except InvalidHandle:
            # A transition destroyed a subscription in one thread while the
            # executor was about to wait for it in another. rclpy skips the
            # subscription in that case but not its QoS events; go on without it.
            continue
