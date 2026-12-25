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

"""A detector and a knowledge base for the tests of the servers."""

from justina_interfaces.msg import KnowledgeChanged, VocabularyEntry
from justina_interfaces.srv import GetVocabulary
from justina_vision.detector import Segment
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile

_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeDetector:
    """Sees a coke in the middle of every image and chips on its right."""

    description = 'fake'
    class_ids = ('coke', 'chips', 'water')

    def load(self, params):
        pass

    def detect(self, image):
        segments = []
        for class_id, score, left in (('coke', 0.9, 70), ('chips', 0.6, 120)):
            mask = np.zeros(image.shape[:2], bool)
            mask[50:70, left:left + 20] = True
            segments.append(Segment(class_id, score, (left, 50.0, left + 20.0, 70.0), mask))
        return segments

    def unload(self):
        pass


def publish_catalog(node):
    """Serve what the arena says of the objects of FakeDetector."""
    node.create_service(GetVocabulary, '/knowledge/get_vocabulary', _vocabulary)
    changed = node.create_publisher(KnowledgeChanged, '/knowledge/changed', _LATCHED)
    changed.publish(KnowledgeChanged(kinds=['objects']))


def _vocabulary(request, response):
    if request.kind == 'objects':
        response.entries = [
            VocabularyEntry(id='coke', display_name='coke', category='drinks'),
            VocabularyEntry(id='water', display_name='water', category='drinks'),
            VocabularyEntry(id='chips', display_name='chips', category='snacks')]
    return response
