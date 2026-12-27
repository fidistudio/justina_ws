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


"""The robot's microphone: publishes 16 kHz audio blocks on /hri/audio."""

from audio_common_msgs.msg import AudioData, AudioInfo
from justina_hri.audio_sink import NULL_DEVICE
from justina_hri.vad import SAMPLE_RATE, WINDOW_SAMPLES
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

_CLIPPED_SHARE = 0.01  # of a block at full scale: the voice is distorted
_INFO_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class AudioCapture(Node):
    """
    The only node that opens the microphone; Listen and DetectSound read it.

    Blocks are 512 samples (32 ms) of mono int16 at 16 kHz, what Silero VAD
    takes, and cost 32 kB/s. Going through a topic lets rosbag record the
    audio of a failure and play it back on a PC. ``device: null`` publishes
    nothing (CI, rosbag playback).
    """

    def __init__(self, **kwargs) -> None:
        super().__init__('audio_capture', **kwargs)
        self.declare_parameter('device', 'default')
        self._audio_pub = self.create_publisher(AudioData, 'audio', 50)
        self._info_pub = self.create_publisher(AudioInfo, 'audio_info', _INFO_QOS)
        self._stream = None

    def start(self) -> None:
        """Open the microphone; log and carry on without audio if it fails."""
        self._info_pub.publish(AudioInfo(channels=1, sample_rate=SAMPLE_RATE,
                                         sample_format='S16LE', coding_format='wave'))
        device = self.get_parameter('device').value
        if device == NULL_DEVICE:
            self.get_logger().info('device null: no microphone')
            return
        try:
            import sounddevice  # needs PortAudio, so only when there is a device

            self._stream = sounddevice.InputStream(
                samplerate=SAMPLE_RATE, channels=1, dtype='int16', blocksize=WINDOW_SAMPLES,
                device=None if device == 'default' else _as_device(device),
                callback=self._on_block)
            self._stream.start()
        except Exception as error:  # PortAudio errors have no common base class
            self._stream = None
            self.get_logger().error(f'AUDIO_DEVICE: cannot open {device!r}: {error!r}')

    def stop(self) -> None:
        if self._stream is not None:
            self._stream.abort()
            self._stream.close()
            self._stream = None

    def _on_block(self, block, _frames, _time, status) -> None:
        # Runs on PortAudio's thread; publishing from it is safe.
        if status:
            self.get_logger().warning(f'microphone: {status}', throttle_duration_sec=5.0)
        if is_clipped(block):
            self.get_logger().warning(
                'the microphone is too loud and distorts the voice: lower its volume',
                throttle_duration_sec=5.0)
        self._audio_pub.publish(AudioData(data=block.tobytes()))


def is_clipped(block: np.ndarray) -> bool:
    """Tell whether int16 audio reached the maximum, which flattens the voice."""
    limits = np.iinfo(np.int16)
    return np.mean((block == limits.max) | (block == limits.min)) >= _CLIPPED_SHARE


def _as_device(device: str) -> int | str:
    return int(device) if device.isdigit() else device
