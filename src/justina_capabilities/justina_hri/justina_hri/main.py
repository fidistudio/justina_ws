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

from justina_hri.audio_sink import AudioSink
from justina_hri.say_server import SayServer
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    sink = AudioSink()  # shared by every Skill of the process that plays sound
    say = SayServer(sink)
    # Several threads: a long sentence must not block cancels or transitions.
    executor = MultiThreadedExecutor()
    executor.add_node(say)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        sink.stop()
        say.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
