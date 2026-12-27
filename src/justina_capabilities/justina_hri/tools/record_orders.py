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
Record the orders of orders_to_record.yaml with a person's voice.

    python3 src/justina_capabilities/justina_hri/tools/record_orders.py --speaker fidel

It shows each order: press Enter, wait a second, say it, and press Enter again.
Use the microphone of the robot, at the distance at which people will talk to it.
An order already recorded is skipped, so it can be stopped with Ctrl+C and
continued later; to repeat one, delete its file. The recordings stay in
recordings/<speaker>, which git ignores.
"""

import argparse
from pathlib import Path
import threading
import wave

from justina_hri.vad import SAMPLE_RATE
import sounddevice
import yaml

_ORDERS = Path(__file__).with_name('orders_to_record.yaml')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--speaker', required=True, help='name of the folder')
    parser.add_argument('--folder', type=Path, default=Path('recordings'))
    options = parser.parse_args()

    folder = options.folder / options.speaker
    folder.mkdir(parents=True, exist_ok=True)
    orders = yaml.safe_load(_ORDERS.read_text())
    try:
        for number, order in enumerate(orders, 1):
            path = folder / f'{number:02}.wav'
            if path.exists():
                continue
            print(f"\n{number} of {len(orders)}:  {order['say']}")
            input('Enter to start ')
            save(path, record())
    except KeyboardInterrupt:
        print('\nstopped; run it again to continue')
        return
    print(f'\nready: {folder}')


def record() -> bytes:
    """Record until Enter, as audio_capture does: mono int16 at 16 kHz."""
    blocks = []
    started = threading.Event()

    def on_block(block, *_) -> None:
        blocks.append(bytes(block))
        started.set()

    with sounddevice.RawInputStream(samplerate=SAMPLE_RATE, channels=1, dtype='int16',
                                    callback=on_block):
        if not started.wait(timeout=5.0):  # the sound server takes a moment to start
            raise RuntimeError('the microphone gives no audio')
        input('Recording: wait a second, say it, and press Enter ')
    return b''.join(blocks)


def save(path: Path, samples: bytes) -> None:
    with wave.open(str(path), 'wb') as file:
        file.setnchannels(1)
        file.setsampwidth(2)
        file.setframerate(SAMPLE_RATE)
        file.writeframes(samples)


if __name__ == '__main__':
    main()
