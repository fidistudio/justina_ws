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
Save the map that slam_toolbox is building, for one venue.

    ros2 run justina_navigation save_map <venue> [--maps-dir DIR]

Writes, in <maps-dir>/<venue>/:
    map.yaml, map.pgm             the map that navigation.launch.py loads
    map.posegraph, map.data       the slam_toolbox state, to continue the map

<maps-dir> defaults to $JUSTINA_MAPS_DIR, or ~/justina_maps when it is unset;
navigation.launch.py looks in the same place.
"""

import argparse
import os
from pathlib import Path
import sys

import rclpy
from rclpy.client import Client
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from slam_toolbox.srv import SaveMap, SerializePoseGraph

SERVICE_TIMEOUT = 5.0
# Writing the image runs map_saver_cli, which takes a few seconds to start.
CALL_TIMEOUT = 30.0


def default_maps_dir() -> Path:
    return Path(os.environ.get('JUSTINA_MAPS_DIR', Path.home() / 'justina_maps'))


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('venue', help='name of the venue, e.g. biorobotics_lab')
    parser.add_argument('--maps-dir', type=Path, default=default_maps_dir())
    return parser.parse_args(argv)


def call(node: Node, client: Client, request) -> object | None:
    """Call a service and wait for its answer; None if it does not answer."""
    if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT):
        node.get_logger().error(f'{client.srv_name} is not available; is slam_toolbox running?')
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT)
    return future.result() if future.done() else None


def save(node: Node, prefix: Path) -> bool:
    """Save the occupancy grid and the pose graph, both under the same prefix."""
    save_map = SaveMap.Request()
    save_map.name.data = str(prefix)
    answer = call(node, node.create_client(SaveMap, 'slam_toolbox/save_map'), save_map)
    if answer is None or answer.result != SaveMap.Response.RESULT_SUCCESS:
        node.get_logger().error(f'Could not save the map in {prefix}.yaml')
        return False

    serialize = SerializePoseGraph.Request(filename=str(prefix))
    answer = call(
        node, node.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map'), serialize)
    if answer is None or answer.result != SerializePoseGraph.Response.RESULT_SUCCESS:
        node.get_logger().error(f'Could not save the pose graph in {prefix}.posegraph')
        return False

    node.get_logger().info(f'Map saved in {prefix.parent}')
    return True


def main(argv: list[str] | None = None) -> None:
    args = parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    venue_dir = args.maps_dir.expanduser().resolve() / args.venue
    venue_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Node('save_map')
    try:
        ok = save(node, venue_dir / 'map')
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
