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


import time

from justina_hri.audio_capture import is_clipped
from justina_hri.audio_sink import AudioSink, NULL_DEVICE
from justina_hri.tts import SilentBackend, split_sentences
import numpy as np


def test_split_sentences():
    assert split_sentences(' Hi there.  How are you? Fine! ') == [
        'Hi there.', 'How are you?', 'Fine!']
    assert split_sentences('No end mark') == ['No end mark']
    assert split_sentences('   ') == []


def test_silent_backend_lasts_as_long_as_the_text():
    backend = SilentBackend()
    backend.load({'length_scale': 1.0})
    speech = backend.synthesize('x' * 10)
    assert speech.samples.dtype == np.int16
    assert abs(speech.duration_s - 0.6) < 1e-6


def test_null_sink_plays_in_real_time_and_can_be_cut():
    sink = AudioSink()
    sink.start(NULL_DEVICE, 16000)
    samples = np.zeros(16000 // 2, dtype=np.int16)  # 0.5 s

    start = time.monotonic()
    assert sink.play(samples, keep_going=lambda: True)
    assert time.monotonic() - start >= 0.45

    start = time.monotonic()
    assert not sink.play(samples, keep_going=lambda: time.monotonic() - start < 0.15)
    assert time.monotonic() - start < 0.4

    sink.stop()
    assert not sink.play(samples, keep_going=lambda: True)


def test_a_voice_over_the_maximum_is_clipped():
    voice = np.sin(np.linspace(0.0, 60.0, 512)) * 32767
    assert not is_clipped((0.9 * voice).astype(np.int16))
    assert is_clipped((3.0 * voice).clip(-32768, 32767).astype(np.int16))
