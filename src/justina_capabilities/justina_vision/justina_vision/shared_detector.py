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

"""The object detector and what the arena says of its classes, for every Skill that uses them."""

import threading

from justina_interfaces.msg import KnowledgeChanged
from justina_interfaces.srv import GetVocabulary
from justina_skill_utils import load_plugin
from justina_vision.detector import Detector, Segment
from justina_vision.object_catalog import ObjectCatalog, ObjectEntry
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future

DETECTOR_GROUP = 'justina_vision.detectors'
VOCABULARY_SERVICE = '/knowledge/get_vocabulary'
OBJECTS = 'objects'  # the kind of the knowledge base that it reads
_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
_CATALOG_TIMEOUT_S = 2.0

_DETECTOR_PARAMETERS = ('model', 'device', 'min_score', 'max_overlap')


class SharedDetector(Node):
    """
    One detector for the whole process, however many Skills need it.

    It is loaded while some Skill holds it, as RgbdSource does with the camera,
    so two Skills take the VRAM of one model. ONNX Runtime lets several threads
    run it at once.
    """

    def __init__(self, **kwargs) -> None:
        super().__init__('detector', **kwargs)
        self.declare_parameter('backend', 'onnx')
        self.declare_parameter('model', '')
        self.declare_parameter('device', 'auto')  # auto, cuda or cpu
        self.declare_parameter('min_score', 0.35)
        self.declare_parameter('max_overlap', 0.6)
        self._lock = threading.Lock()
        self._users = 0
        self._detector: Detector | None = None
        self._catalog = ObjectCatalog()
        self._has_catalog = threading.Event()
        self._vocabulary_client = None
        self._changed_sub = None

    def acquire(self) -> None:
        """Load the model for its first user; raise if it cannot run. Then call release."""
        with self._lock:
            if self._users == 0:
                detector = load_plugin(DETECTOR_GROUP, self._param('backend'))()
                detector.load({name: self._param(name) for name in _DETECTOR_PARAMETERS})
                self._detector = detector
                self._follow_knowledge()
                self.get_logger().info(
                    f'ready: {detector.description}, {len(detector.class_ids)} classes')
            self._users += 1

    def release(self) -> None:
        """Free the model once nobody uses it."""
        with self._lock:
            self._users -= 1
            if self._users > 0:
                return
            self.destroy_subscription(self._changed_sub)
            self.destroy_client(self._vocabulary_client)
            self._detector.unload()
            self._detector = self._changed_sub = self._vocabulary_client = None
            self._has_catalog.clear()

    def detect(self, image: np.ndarray) -> list[Segment]:
        """Find the objects of an RGB image, best first."""
        return self._detector.detect(image)

    def match(self, queries: list[str]) -> set[str]:
        """Return the classes that any query means: an id, a name or a category."""
        if not self._has_catalog.wait(_CATALOG_TIMEOUT_S):
            self.get_logger().warning('no knowledge base: only object ids work as queries',
                                      throttle_duration_sec=30.0)
        return self._catalog.match(queries, self._detector.class_ids)

    def category(self, class_id: str) -> str:
        """Return the category of a class, or '' if the arena does not have it."""
        return self._catalog.category(class_id)

    def _follow_knowledge(self) -> None:
        group = MutuallyExclusiveCallbackGroup()  # answers arrive while a goal runs
        self._vocabulary_client = self.create_client(
            GetVocabulary, VOCABULARY_SERVICE, callback_group=group)
        self._changed_sub = self.create_subscription(
            KnowledgeChanged, '/knowledge/changed', self._on_knowledge_changed, _LATCHED,
            callback_group=group)

    def _on_knowledge_changed(self, changed: KnowledgeChanged) -> None:
        # The topic is latched, so this also runs once after loading.
        client = self._vocabulary_client
        if client is not None and OBJECTS in changed.kinds:
            request = GetVocabulary.Request(kind=OBJECTS)
            client.call_async(request).add_done_callback(self._on_vocabulary)

    def _on_vocabulary(self, future: Future) -> None:
        detector = self._detector
        if future.result() is None or detector is None:
            return
        self._catalog = ObjectCatalog({
            entry.id: ObjectEntry(frozenset((entry.display_name, *entry.aliases)), entry.category)
            for entry in future.result().entries})
        self._has_catalog.set()
        if unseen := set(self._catalog) - set(detector.class_ids):
            self.get_logger().warning(
                f'the detector does not know {sorted(unseen)}: export it again from the arena')
        if unknown := [name for name in detector.class_ids if name not in self._catalog]:
            self.get_logger().warning(f'the arena does not have {unknown}, but the detector does')

    def _param(self, name: str):
        return self.get_parameter(name).value
