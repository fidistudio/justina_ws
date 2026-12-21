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


"""The hri process: the Skills that own the microphone and the speaker."""

import argparse

from justina_hri.audio_capture import AudioCapture
from justina_hri.audio_sink import AudioSink
from justina_hri.listen_server import ListenServer
from justina_hri.say_server import SayServer
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--autostart', choices=('true', 'false'), default='false',
                        help='configure and activate Say and Listen right away')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args)[1:])

    sink = AudioSink()  # shared by every Skill of the process that plays sound
    capture = AudioCapture()
    skills = [SayServer(sink), ListenServer(sink)]
    capture.start()
    if options.autostart == 'true':
        for skill in skills:
            _bring_up(skill)
    # Several threads: a long sentence or a transcription must not block
    # cancels, transitions or the other Skill.
    executor = MultiThreadedExecutor()
    for node in (capture, *skills):
        executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        capture.stop()
        sink.stop()
        for node in (capture, *skills):
            node.destroy_node()
        rclpy.try_shutdown()


def _bring_up(skill) -> None:
    if skill.trigger_configure() == TransitionCallbackReturn.SUCCESS:
        skill.trigger_activate()


if __name__ == '__main__':
    main()
