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

"""Attributes of an object that simple rules can tell from its pixels."""

from collections import Counter

import cv2
import numpy as np

# Upper hue of each color, in OpenCV's 0 to 180 scale; red closes the circle.
_HUES = ((8, 'red'), (22, 'orange'), (35, 'yellow'), (85, 'green'), (130, 'blue'),
         (155, 'purple'), (170, 'pink'), (180, 'red'))
_MIN_SATURATION = 60  # below it, a pixel is black, gray or white
_MIN_VALUE = 50
_MIN_COLORED = 0.25  # share of the pixels
_MAX_GAIN = 1.6  # of a color channel; more would be the color of the scene, not of the light

# The camera stores brightness as sRGB, but light adds and scales in linear values.
_SRGB = np.arange(256) / 255.0
_LINEAR = np.where(_SRGB <= 0.04045, _SRGB / 12.92, ((_SRGB + 0.055) / 1.055) ** 2.4)


def light_gains(image: np.ndarray) -> np.ndarray:
    """
    Return the gain of each channel that makes the light of an RGB image white.

    It takes the scene as gray on average, so any color left is that of the
    light. That needs the whole image: an object alone does have a color.
    """
    mean = np.array([
        _LINEAR @ cv2.calcHist([image], [channel], None, [256], [0, 256]).ravel()
        for channel in range(3)]) / image[..., 0].size
    return np.clip(mean.mean() / np.maximum(mean, 1e-6), 1.0 / _MAX_GAIN, _MAX_GAIN)


def dominant_color(pixels: np.ndarray, gains: np.ndarray) -> str:
    """
    Return the name of the color that best describes (N, 3) RGB pixels.

    ``gains`` come from ``light_gains`` of the image, so that a white cup is
    white under a yellow lamp too.

    People call a can with red and white print red, so black, gray and white
    only count when hardly any pixel has a color of its own.
    """
    linear = np.minimum(_LINEAR[pixels] * gains, 1.0)
    pixels = np.searchsorted(_LINEAR, linear).astype(np.uint8)
    hsv = cv2.cvtColor(pixels.reshape(-1, 1, 3), cv2.COLOR_RGB2HSV).reshape(-1, 3)
    hue, saturation, value = hsv.T
    is_colored = (saturation >= _MIN_SATURATION) & (value >= _MIN_VALUE)
    if is_colored.mean() < _MIN_COLORED:
        brightness = np.median(value)
        return 'black' if brightness < _MIN_VALUE else 'gray' if brightness < 180 else 'white'
    limits, names = zip(*_HUES)
    counts = Counter()
    for index, count in enumerate(np.bincount(np.searchsorted(limits, hue[is_colored]))):
        counts[names[index]] += int(count)  # red comes twice
    return counts.most_common(1)[0][0]
