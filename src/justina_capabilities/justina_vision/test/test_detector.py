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

"""OnnxDetector with a fake ONNX Runtime: what goes into the model and what comes out."""

import sys
from types import SimpleNamespace

from justina_vision.detector import OnnxDetector
from justina_vision.onnx_model import letterbox
import numpy as np
import pytest

INPUT_SIZE = (96, 128)
PARAMS = {'model': __file__,  # any file: the runtime is fake
          'device': 'auto', 'min_score': 0.35, 'max_overlap': 0.6}


def row(x, y, width, height, coke, chips):
    """Return one prediction with two classes and two mask coefficients."""
    return [x, y, width, height, coke, chips, 1.0, 0.0]


class FakeSession:
    """Answers the same predictions to every image."""

    predictions = ()

    def __init__(self, model, providers):
        self.providers = [name if isinstance(name, str) else name[0] for name in providers]

    def get_providers(self):
        return self.providers

    def get_inputs(self):
        return [SimpleNamespace(name='images', shape=[1, 3, *INPUT_SIZE])]

    def get_modelmeta(self):
        return SimpleNamespace(custom_metadata_map={'names': "{0: 'coke', 1: 'chips'}"})

    def run(self, _outputs, inputs):
        assert inputs['images'].shape == (1, 3, *INPUT_SIZE)
        assert inputs['images'].dtype == np.float32
        predictions = np.array(self.predictions, np.float32).reshape(-1, 8)
        prototypes = np.full((2, INPUT_SIZE[0] // 4, INPUT_SIZE[1] // 4), -1.0, np.float32)
        prototypes[0, :, :16] = 1.0  # the first mask covers the left half
        return predictions.T[np.newaxis], prototypes[np.newaxis]


@pytest.fixture
def detector(monkeypatch):
    runtime = SimpleNamespace(InferenceSession=FakeSession,
                              get_available_providers=lambda: ['CPUExecutionProvider'])
    monkeypatch.setitem(sys.modules, 'onnxruntime', runtime)
    detector = OnnxDetector()
    detector.load(PARAMS)
    return detector


def test_reads_the_classes_from_the_model(detector):
    assert detector.class_ids == ('coke', 'chips')
    detector.unload()
    assert detector.class_ids == ()


def test_asking_for_a_gpu_that_is_not_there_fails(detector):
    with pytest.raises(RuntimeError):
        detector.load(PARAMS | {'device': 'cuda'})


def test_a_missing_model_says_how_to_get_it():
    with pytest.raises(FileNotFoundError, match='export the detector'):
        OnnxDetector().load(PARAMS | {'model': 'no_such_model.onnx'})


def test_overlapping_boxes_are_one_object_of_the_best_class(detector, monkeypatch):
    monkeypatch.setattr(FakeSession, 'predictions', [
        row(40, 40, 20, 40, 0.5, 0.0),
        row(41, 40, 20, 40, 0.0, 0.9),
        row(100, 40, 20, 40, 0.6, 0.0),
        row(70, 70, 20, 20, 0.2, 0.1),  # noise
    ])
    segments = detector.detect(np.zeros((*INPUT_SIZE, 3), np.uint8))
    assert [segment.class_id for segment in segments] == ['chips', 'coke']
    assert segments[0].score == pytest.approx(0.9)


def test_boxes_and_masks_are_in_pixels_of_the_image(detector, monkeypatch):
    monkeypatch.setattr(FakeSession, 'predictions', [row(64, 40, 40, 20, 0.8, 0.0)])
    image_size = (192, 256)  # twice the model input
    segment, = detector.detect(np.zeros((*image_size, 3), np.uint8))
    assert segment.box == pytest.approx((88, 60, 168, 100))
    assert segment.mask.shape == image_size
    rows, columns = np.nonzero(segment.mask)
    assert (rows.min(), rows.max()) == (60, 99)
    assert columns.min() == 88
    assert columns.max() == pytest.approx(128, abs=4)  # only the left half


def test_letterbox_keeps_the_proportions():
    batch, scale = letterbox(np.full((100, 200, 3), 255, np.uint8), INPUT_SIZE)
    assert batch.shape == (1, 3, *INPUT_SIZE)
    assert scale == pytest.approx(0.64)
    assert batch[0, 0, 63, 127] == pytest.approx(1.0)
    assert batch[0, 0, 70, 127] == pytest.approx(114 / 255)  # padding
