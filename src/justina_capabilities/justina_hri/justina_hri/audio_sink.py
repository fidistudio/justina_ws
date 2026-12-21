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


"""The robot's speaker: plays mono audio and can be cut at any block."""

from collections.abc import Callable
import threading
import time

import numpy as np

NULL_DEVICE = 'null'
_BLOCK_S = 0.1  # how often play() checks whether to keep going


class AudioSink:
    """
    One output stream, started on activate and stopped on deactivate.

    ``device`` is a sounddevice name or index, ``'default'`` for the system
    default, or ``'null'`` to discard audio in real time (CI, no speakers).
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stream = None
        self._open = False
        self._sample_rate = 0

    @property
    def sample_rate(self) -> int:
        """Sample rate of the open stream; 0 while closed."""
        return self._sample_rate if self._open else 0

    def start(self, device: str, sample_rate: int) -> None:
        """Open the device; raise if it cannot be opened."""
        stream = None
        if device != NULL_DEVICE:
            import sounddevice  # needs PortAudio, so only when there is a device

            stream = sounddevice.OutputStream(
                samplerate=sample_rate, channels=1, dtype='int16',
                device=None if device == 'default' else _as_device(device))
            stream.start()
        with self._lock:
            self._stream, self._open, self._sample_rate = stream, True, sample_rate

    def play(self, samples: np.ndarray, keep_going: Callable[[], bool]) -> bool:
        """Play ``samples`` block by block; return False if cut short."""
        block = max(1, int(self._sample_rate * _BLOCK_S))
        for start in range(0, len(samples), block):
            if not keep_going():
                return False
            chunk = samples[start:start + block]
            with self._lock:
                if not self._open:
                    return False
                if self._stream is not None:
                    # Blocks until the device takes the block.
                    self._stream.write(chunk.reshape(-1, 1))
                    continue
            time.sleep(len(chunk) / self._sample_rate)
        return True

    def stop(self) -> None:
        with self._lock:
            stream, self._stream, self._open = self._stream, None, False
        if stream is not None:
            stream.abort()
            stream.close()


def _as_device(device: str) -> int | str:
    return int(device) if device.isdigit() else device
