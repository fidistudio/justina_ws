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

"""OpenCvFaceRecognizer with fake models: the real ones are not in the repository."""

from types import SimpleNamespace

import cv2
from justina_vision.face_recognizer import Face, OpenCvFaceRecognizer, sharpness
import numpy as np
import pytest

IMAGE = np.zeros((100, 200, 3), np.uint8)


class FakeDetector:
    """Finds a large face and a small one."""

    def setInputSize(self, size):  # noqa: N802, the name is OpenCV's
        assert size == (200, 100)

    def detect(self, image):
        rows = np.zeros((2, 15), np.float32)
        rows[:, :4] = (10, 20, 40, 50), (100, 20, 8, 10)
        return 1, rows


class FakeEmbedder:
    """Gives every face the same features."""

    def alignCrop(self, image, face):  # noqa: N802
        return image

    def feature(self, image):
        return np.array([[3.0, 4.0]], np.float32)


@pytest.fixture
def recognizer(monkeypatch, tmp_path):
    monkeypatch.setattr(
        cv2, 'FaceDetectorYN', SimpleNamespace(create=lambda *args: FakeDetector()))
    monkeypatch.setattr(
        cv2, 'FaceRecognizerSF', SimpleNamespace(create=lambda *args: FakeEmbedder()))
    model = tmp_path / 'model.onnx'
    model.touch()
    recognizer = OpenCvFaceRecognizer()
    recognizer.load({'face_detector_model': str(model), 'face_embedder_model': str(model),
                     'min_face_score': 0.6, 'min_face_px': 28})
    return recognizer


def test_leaves_out_the_faces_that_are_too_small(recognizer):
    face, = recognizer.find_faces(IMAGE)
    assert face.box == (10.0, 20.0, 50.0, 70.0)


def test_the_embedding_has_length_one(recognizer):
    face, = recognizer.find_faces(IMAGE)
    assert recognizer.embed(IMAGE, face).tolist() == pytest.approx([0.6, 0.8])


def test_a_moved_photo_is_less_sharp_in_any_light():
    photo = np.random.default_rng(0).integers(0, 200, (100, 200, 3), np.uint8)
    photo = cv2.GaussianBlur(photo, (5, 5), 0)
    face = Face((-5.0, 20.0, 60.0, 90.0), np.zeros(0))
    moved = cv2.blur(photo, (9, 1))
    assert sharpness(moved, face) < 0.7 * sharpness(photo, face)
    assert sharpness(photo // 2, face) == pytest.approx(sharpness(photo, face), rel=0.1)


def test_says_how_to_get_a_missing_model():
    with pytest.raises(FileNotFoundError, match='README'):
        OpenCvFaceRecognizer().load({'face_detector_model': 'missing.onnx'})
