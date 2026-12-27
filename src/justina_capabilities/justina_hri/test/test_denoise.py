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


"""to_audio: the strength says how much of the noise is removed."""

from justina_hri.denoise import to_audio
from justina_hri.utterance_segmenter import Utterance
from justina_hri.vad import SAMPLE_RATE
import numpy as np
import pytest


@pytest.fixture
def hiss():
    noise = np.random.default_rng(0).normal(0, 1000, 2 * SAMPLE_RATE).astype(np.int16)
    return Utterance(noise[SAMPLE_RATE:], noise[:SAMPLE_RATE], SAMPLE_RATE)


def test_strength_zero_leaves_the_audio_as_it_is(hiss):
    np.testing.assert_allclose(to_audio(hiss, 0.0), hiss.samples / 32768, atol=1e-6)


def test_more_strength_leaves_less_noise(hiss):
    pytest.importorskip('noisereduce')
    raw, soft, strong = (to_audio(hiss, strength).std() for strength in (0.0, 0.7, 1.0))
    assert strong < soft < raw
