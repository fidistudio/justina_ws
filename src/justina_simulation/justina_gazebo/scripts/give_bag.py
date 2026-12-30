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
Put a bag in Justina's left hand in Gazebo, as a person would.

Run it when she says that her hand is ready. A post holds the bag until Enter is pressed:
do it when she says that she has the bag.
"""

import math
from pathlib import Path
import re
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HANDLE_IN_FINGERS = 0.015  # m past the grasping frame
BAG_HEIGHT = 0.40  # m from the handle to the bottom
POST = """<sdf version="1.9"><model name="post"><static>true</static><link name="link">
<collision name="box"><geometry><box><size>0.05 0.2 {0}</size></box></geometry></collision>
<visual name="box"><geometry><box><size>0.05 0.2 {0}</size></box></geometry></visual>
</link></model></sdf>"""


def robot_pose() -> tuple[float, float, float]:
    """Return x, y and yaw in the world, which is not exactly where the map says."""
    text = subprocess.run(['gz', 'model', '-m', 'justina', '-p'], check=True,
                          capture_output=True, text=True).stdout
    position, angles = re.findall(r'\[(\S+) (\S+) (\S+)\]', text)[:2]
    return float(position[0]), float(position[1]), float(angles[2])


def hand_position() -> tuple[float, float, float]:
    """Return where the left hand is, from the base."""
    rclpy.init()
    node = Node('give_bag')
    buffer = Buffer()
    TransformListener(buffer, node, spin_thread=True)
    transform = buffer.lookup_transform(
        'base_footprint', 'gripper_left_grasping_frame', Time(), Duration(seconds=5.0))
    rclpy.shutdown()
    hand = transform.transform.translation
    return hand.x, hand.y, hand.z


def create(name: str, file: Path, x: float, y: float, z: float, yaw: float) -> None:
    subprocess.run(
        ['ros2', 'run', 'ros_gz_sim', 'create', '-name', name, '-file', str(file),
         '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw)], check=True)


def remove(world: str, name: str) -> None:
    subprocess.run(
        ['gz', 'service', '-s', f'/world/{world}/remove', '--reqtype', 'gz.msgs.Entity',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
         '--req', f'name: "{name}", type: MODEL'], check=True)


def main() -> None:
    x, y, yaw = robot_pose()
    front, left, height = hand_position()
    front += HANDLE_IN_FINGERS
    x += front * math.cos(yaw) - left * math.sin(yaw)
    y += front * math.sin(yaw) + left * math.cos(yaw)
    bag = Path(get_package_share_directory('justina_gazebo_worlds'), 'models/bag/model.sdf')
    with tempfile.TemporaryDirectory() as folder:
        post = Path(folder, 'post.sdf')
        post_height = height - BAG_HEIGHT - 0.015
        post.write_text(POST.format(post_height))
        create('post', post, x, y, post_height / 2.0, yaw)
        create('bag', bag, x, y, height - 0.012, yaw + math.pi / 2.0)
        input('Press Enter when she has the bag. ')
    remove('biorobotics_lab', 'post')


if __name__ == '__main__':
    main()
