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

"""Prepare an utterance for the speech recognizer."""

from justina_hri.utterance_segmenter import Utterance
import numpy as np

_MIN_NOISE_S = 0.25  # shorter noise profiles are not worth it: denoise without one


def to_audio(utterance: Utterance, strength: float) -> np.ndarray:
    """Return float32 audio without ``strength`` (0 to 1) of its background noise."""
    audio = utterance.samples.astype(np.float32) / 32768.0
    if strength <= 0.0:
        return audio
    import noisereduce  # imported here: only when it is used

    noise = utterance.noise.astype(np.float32) / 32768.0
    if len(noise) >= _MIN_NOISE_S * utterance.sample_rate:
        audio = noisereduce.reduce_noise(y=audio, sr=utterance.sample_rate,
                                         y_noise=noise, stationary=True,
                                         prop_decrease=strength)
    else:
        audio = noisereduce.reduce_noise(y=audio, sr=utterance.sample_rate,
                                         prop_decrease=strength)
    return audio.astype(np.float32)
