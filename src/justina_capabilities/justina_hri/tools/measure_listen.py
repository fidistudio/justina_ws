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
Compare speech recognition models with the recordings of record_orders.py.

    python3 src/justina_capabilities/justina_hri/tools/measure_listen.py

Each recording goes through what Listen does: Silero VAD cuts the phrase and
Whisper transcribes it. Each model is measured with and without hints (the
names of the knowledge base) and with three values of denoise_strength. The
models that are missing are downloaded into the models folder.
"""

import argparse
from itertools import product
import multiprocessing
import os
from pathlib import Path
import statistics
import time
import wave

from justina_hri.asr import FasterWhisperBackend
from justina_hri.denoise import to_audio
from justina_hri.utterance_segmenter import Utterance, UtteranceSegmenter
from justina_hri.vad import SAMPLE_RATE, SileroVad, WINDOW_SAMPLES
from justina_hri.vocabulary_matcher import normalize, VocabEntry, VocabularyMatcher
from justina_skill_utils import used_vram
import numpy as np
import yaml

_PACKAGE = Path(__file__).resolve().parents[1]
_ORDERS = Path(__file__).with_name('orders_to_record.yaml')
_DENOISE_STRENGTHS = (0.0, 0.7, 1.0)
_MIN_SILENCE_MS = 1200  # what the understand mission asks for


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--models', nargs='+', default=['small', 'medium', 'large-v3-turbo'])
    parser.add_argument('--folder', type=Path, default=Path('recordings'))
    parser.add_argument('--arena', type=Path,
                        default=_PACKAGE.parents[1]
                        / 'justina_knowledge/config/arenas/biorobotics_lab.yaml')
    parser.add_argument('--download-root', default=str(
        Path(os.environ.get('JUSTINA_MODELS_DIR', 'models')) / 'whisper'))
    parser.add_argument('--verbose', action='store_true', help='print every wrong transcription')
    options = parser.parse_args()

    params = yaml.safe_load((_PACKAGE / 'config/hri.yaml').read_text())
    params = params['/hri/listen']['ros__parameters']
    params['download_root'] = options.download_root
    hints = read_hints(options.arena)
    os.environ['HF_HUB_OFFLINE'] = '0'  # the image turns downloads off
    spawn = multiprocessing.get_context('spawn')
    for model in options.models:  # one process for each, so that their VRAM does not add up
        process = spawn.Process(
            target=measure, args=(model, params, options.folder, hints, options.verbose))
        process.start()
        process.join()


def measure(model: str, params: dict, folder: Path, hints: str, verbose: bool) -> None:
    recordings = list(read_recordings(folder, params))
    if not recordings:
        print(f'no recordings in {folder}: run record_orders.py first')
        return
    backend = FasterWhisperBackend()
    backend.load({**params, 'model_gpu': model, 'model_cpu': model})
    print(f'\n{backend.description}, {len(recordings)} recordings', flush=True)
    for with_hints, strength in product((False, True), _DENOISE_STRENGTHS):
        hits, seconds = 0, []
        name = f"  {'hints' if with_hints else 'no hints'}, denoise {strength}"
        for path, order, utterance in recordings:
            text = ''
            if utterance is not None:
                audio = to_audio(utterance, strength)
                start = time.monotonic()
                text = backend.transcribe(audio, hints if with_hints else None).text
                seconds.append(time.monotonic() - start)
            is_right = has_names(text, order['names'])
            hits += is_right
            if verbose and not is_right:
                print(f"    {path}: {order['say']!r} -> {text!r}")
        print(f'{name:24} right: {hits} of {len(recordings)} ({100 * hits / len(recordings):.0f}'
              f' %), median {statistics.median(seconds):.2f} s, longest {max(seconds):.2f} s',
              flush=True)
    print(f'  VRAM of the process: {used_vram(os.getpid())} (the CUDA context included)')


def has_names(text: str, names: list[str]) -> bool:
    heard = f' {normalize(text)} '
    return all(f' {normalize(name)} ' in heard for name in names)


def read_recordings(folder: Path, params: dict):
    """Yield the file, the order and the phrase that Listen would cut, or None."""
    orders = yaml.safe_load(_ORDERS.read_text())
    detector = SileroVad()
    for path in sorted(folder.glob('*/[0-9][0-9].wav')):
        with wave.open(str(path)) as file:
            samples = np.frombuffer(file.readframes(file.getnframes()), np.int16)
        utterance = cut(samples, detector, params)
        if utterance is None:
            print(f'{path}: no voice')
        elif np.array_equal(utterance.samples[:SAMPLE_RATE // 10], samples[:SAMPLE_RATE // 10]):
            print(f'{path}: the voice starts with the file; record it again')
        yield path, orders[int(path.stem) - 1], utterance


def cut(samples: np.ndarray, detector: SileroVad, params: dict) -> Utterance | None:
    segmenter = UtteranceSegmenter(
        detector, SAMPLE_RATE, params['vad_threshold'], _MIN_SILENCE_MS,
        params['max_utterance_s'], params['min_speech_ms'])
    # Silence at the end, for a recording stopped right after the last word.
    samples = np.concatenate([samples, np.zeros(2 * SAMPLE_RATE, np.int16)])
    for start in range(0, len(samples) - WINDOW_SAMPLES, WINDOW_SAMPLES):
        utterance = segmenter.push(samples[start:start + WINDOW_SAMPLES])
        if utterance is not None:
            return utterance
    return None


def read_hints(arena_file: Path) -> str:
    """Return what Listen tells Whisper with vocabulary_kind 'objects locations'."""
    arena = yaml.safe_load(arena_file.read_text())
    kinds = ('objects', 'locations')
    matcher = VocabularyMatcher(threshold=1.0)
    for kind in kinds:
        matcher.update(kind, (
            VocabEntry(item['id'], (item['display_name'], *item.get('aliases', ()),
                                    item['id'].replace('_', ' ')))
            for item in arena[kind]))
    return matcher.prompt(kinds)


if __name__ == '__main__':
    main()
