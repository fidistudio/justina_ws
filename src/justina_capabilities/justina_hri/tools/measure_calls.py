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
Count the calls that DetectCall hears in some recordings.

    arecord -f S16_LE -r 16000 -c 1 calls.wav       # Ctrl+C ends it
    python3 src/justina_capabilities/justina_hri/tools/measure_calls.py calls.wav noise.wav

Use the microphone of the robot, with the base moving. In one recording call her some
times, from 1 and 2 m; in another one talk, but do not call her: what it hears there is a
false alarm. The parameters are the ones of hri.yaml.
"""

import argparse
import os
from pathlib import Path
import time
import wave

from justina_hri.asr import FasterWhisperBackend
from justina_hri.denoise import to_audio
from justina_hri.utterance_segmenter import UtteranceSegmenter
from justina_hri.vad import SAMPLE_RATE, SileroVad, WINDOW_SAMPLES
from justina_hri.vocabulary_matcher import match_phrase
import numpy as np
import yaml

_PACKAGE = Path(__file__).resolve().parents[1]
_DOWNLOAD_ROOT = Path(os.environ.get('JUSTINA_WHISPER_DIR', 'models/whisper'))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('recordings', nargs='+', type=Path)
    parser.add_argument('--download-root', default=str(_DOWNLOAD_ROOT))
    options = parser.parse_args()

    params = yaml.safe_load((_PACKAGE / 'config/hri.yaml').read_text())
    params = params['/hri/detect_call']['ros__parameters']
    params |= {'download_root': options.download_root, 'model_gpu': params['model_cpu']}
    asr, vad = FasterWhisperBackend(), SileroVad()
    asr.load(params)
    for path in options.recordings:
        measure(path, asr, vad, params)


def measure(path: Path, asr: FasterWhisperBackend, vad: SileroVad, params: dict) -> None:
    """Print every phrase with its second, and mark the calls."""
    segmenter = UtteranceSegmenter(
        vad, SAMPLE_RATE, params['vad_threshold'], params['min_silence_ms'],
        params['max_utterance_s'], params['min_speech_ms'])
    samples = read(path)
    hint = ', '.join(params['phrases'])
    calls, slowest = 0, 0.0
    for start in range(0, len(samples) - WINDOW_SAMPLES + 1, WINDOW_SAMPLES):
        utterance = segmenter.push(samples[start:start + WINDOW_SAMPLES])
        if utterance is None:
            continue
        begin = time.perf_counter()
        text = asr.transcribe(to_audio(utterance, 0.0), hint).text
        slowest = max(slowest, time.perf_counter() - begin)
        match = match_phrase(text, params['phrases'], params['match_threshold'])
        calls += match is not None
        print(f'{start / SAMPLE_RATE:7.1f} s  {"CALL" if match else "    "}  {text}')
    print(f'{path}: {calls} calls in {len(samples) / SAMPLE_RATE / 60:.1f} min; '
          f'the slowest phrase took {slowest:.2f} s\n')


def read(path: Path) -> np.ndarray:
    with wave.open(str(path)) as file:
        if (file.getnchannels(), file.getsampwidth(), file.getframerate()) != (1, 2, SAMPLE_RATE):
            raise ValueError(f'{path} is not mono, 16 bits and {SAMPLE_RATE} Hz')
        return np.frombuffer(file.readframes(file.getnframes()), np.int16)


if __name__ == '__main__':
    main()
