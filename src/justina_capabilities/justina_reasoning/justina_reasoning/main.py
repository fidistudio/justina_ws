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

"""The reasoning process: the Skills that use the language model."""

import argparse

from justina_reasoning.llm_server import LlmServer
from justina_skill_utils import spin_skills
import rclpy
from rclpy.lifecycle import TransitionCallbackReturn


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--autostart', choices=('true', 'false'), default='false',
                        help='configure and activate llm_server right away')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args)[1:])

    server = LlmServer()
    try:
        if (options.autostart == 'true'
                and server.trigger_configure() == TransitionCallbackReturn.SUCCESS):
            server.trigger_activate()
        spin_skills((server,))
    finally:
        server.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
