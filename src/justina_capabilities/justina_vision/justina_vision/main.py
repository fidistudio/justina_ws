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

"""The perception_skills process: the Skills that look through the head camera."""

import argparse

from justina_skill_utils import spin_skills
from justina_vision.detect_objects_server import DetectObjectsServer
from justina_vision.perceive_people_server import PerceivePeopleServer
from justina_vision.perceive_placement_server import PerceivePlacementServer
from justina_vision.result_view import ResultView
from justina_vision.rgbd_source import RgbdSource
from justina_vision.shared_detector import SharedDetector
import rclpy
from rclpy.lifecycle import TransitionCallbackReturn


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--autostart', choices=('true', 'false'), default='false',
                        help='configure and activate the Skills right away')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args)[1:])

    # Shared by every Skill of the process.
    source = RgbdSource()
    detector = SharedDetector()
    view = ResultView(source)
    skills = [DetectObjectsServer(source, detector, view), PerceivePeopleServer(source, view),
              PerceivePlacementServer(source, detector, view)]
    if options.autostart == 'true':
        for skill in skills:
            _bring_up(skill)
    try:
        spin_skills((source, detector, *skills))
    finally:
        for node in (*skills, detector, source):
            node.destroy_node()
        rclpy.try_shutdown()


def _bring_up(skill) -> None:
    if skill.trigger_configure() == TransitionCallbackReturn.SUCCESS:
        skill.trigger_activate()


if __name__ == '__main__':
    main()
