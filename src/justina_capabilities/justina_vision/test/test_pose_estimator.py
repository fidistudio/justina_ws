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

"""The YOLO pose decoder, with a fake ONNX Runtime."""

import sys
from types import SimpleNamespace

from justina_vision.pose_estimator import Keypoint, OnnxPoseEstimator
import numpy as np
import pytest

INPUT_SIZE = (96, 128)
PARAMS = {'pose_model': __file__,  # any file: the runtime is fake
          'device': 'auto', 'min_score': 0.5, 'max_overlap': 0.7}


def row(x, y, width, height, score):
    """Return a prediction with every keypoint in the center of its box."""
    return [x, y, width, height, score, *([x, y, 0.8] * len(Keypoint))]


class FakeSession:
    """ONNX Runtime session that answers a fixed prediction."""

    def __init__(self, model, providers):
        pass

    def get_providers(self):
        return ['CPUExecutionProvider']

    def get_inputs(self):
        return [SimpleNamespace(name='images', shape=[1, 3, *INPUT_SIZE])]

    def get_modelmeta(self):
        return SimpleNamespace(custom_metadata_map={'names': "{0: 'person'}"})

    def run(self, _outputs, inputs):
        rows = [row(40, 40, 20, 40, 0.6), row(41, 40, 20, 40, 0.9), row(100, 40, 20, 40, 0.7),
                row(70, 40, 20, 40, 0.2)]
        return [np.array(rows, np.float32).T[np.newaxis]]


def test_each_person_once_in_pixels_of_the_image(monkeypatch):
    monkeypatch.setitem(sys.modules, 'onnxruntime', SimpleNamespace(
        InferenceSession=FakeSession, get_available_providers=lambda: ['CPUExecutionProvider']))
    estimator = OnnxPoseEstimator()
    estimator.load(PARAMS)
    first, second = estimator.estimate(np.zeros((192, 256, 3), np.uint8))  # twice the input
    assert (first.score, second.score) == pytest.approx((0.9, 0.7))
    assert first.box == pytest.approx((62, 40, 102, 120))
    assert first.pixels[Keypoint.NOSE] == pytest.approx((82, 80))
    assert first.confidence[Keypoint.LEFT_HIP] == pytest.approx(0.8)


def test_a_missing_model_says_how_to_get_it():
    with pytest.raises(FileNotFoundError, match='export the pose model'):
        OnnxPoseEstimator().load(PARAMS | {'pose_model': 'no_such_model.onnx'})
