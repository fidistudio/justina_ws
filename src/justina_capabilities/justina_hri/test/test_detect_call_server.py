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

"""The DetectCall Skill through its lifecycle, with a fake recognizer."""

import threading
import time

from audio_common_msgs.msg import AudioData
from justina_hri import detect_call_server
from justina_hri.asr import Transcript
from justina_hri.detect_call_server import DetectCallServer
from justina_interfaces.msg import Attention, ListenState
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeAsr:
    """Hears always the same."""

    description = 'fake'
    text = 'Justina!'

    def load(self, params):
        pass

    def transcribe(self, audio, prompt):
        return Transcript(self.text, 1.0)

    def unload(self):
        pass


class FakeVad:
    """What is loud is a voice."""

    def probability(self, frame):
        return float(np.abs(frame).max() > 1000)

    def reset(self):
        pass


class Harness:
    """The active Skill and the topics around it, spinning in the background."""

    def __init__(self):
        self.skill = DetectCallServer()
        self.peer = rclpy.create_node('peer')
        self.calls = []
        self.peer.create_subscription(Attention, 'attention', self.calls.append, 1)
        self.microphone = self.peer.create_publisher(AudioData, 'audio', 50)
        self.speaking = self.peer.create_publisher(Bool, 'speaking', LATCHED)
        self.listen = self.peer.create_publisher(ListenState, 'listen/state', LATCHED)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.skill)
        self.executor.add_node(self.peer)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.skill.trigger_configure() == TransitionCallbackReturn.SUCCESS
        self.activate()

    def activate(self):
        assert self.skill.trigger_activate() == TransitionCallbackReturn.SUCCESS
        self.wait_until(lambda: self.microphone.get_subscription_count() > 0)

    def wait_until(self, condition):
        """Wait for something that takes longer on a busy computer."""
        deadline = time.monotonic() + 10.0
        while not condition():
            assert time.monotonic() < deadline, 'it did not happen'
            time.sleep(0.01)

    def speak(self):
        """Half a second of voice and one of silence, faster than real time."""
        for level in [5000] * 16 + [0] * 32:
            self.microphone.publish(AudioData(data=np.full(512, level, np.int16).tobytes()))
            time.sleep(0.002)
        time.sleep(0.3)  # for the call to arrive

    def close(self):
        self.executor.shutdown()
        self.peer.destroy_node()
        self.skill.destroy_node()


@pytest.fixture
def harness(monkeypatch):
    monkeypatch.setattr(detect_call_server, 'SileroVad', FakeVad)
    monkeypatch.setattr(detect_call_server, 'load_plugin', lambda group, name: FakeAsr)
    monkeypatch.setattr(FakeAsr, 'text', 'Justina!')
    rclpy.init()
    harness = Harness()
    yield harness
    harness.close()
    rclpy.shutdown()


def test_a_call_is_published_once(harness):
    harness.speak()
    harness.wait_until(lambda: harness.calls)
    time.sleep(0.3)  # for another one, if there were
    assert [call.phrase for call in harness.calls] == ['justina']
    assert harness.calls[0].score == pytest.approx(1.0)


def test_other_words_are_not_a_call(harness, monkeypatch):
    monkeypatch.setattr(FakeAsr, 'text', 'The coke is on the table.')
    harness.speak()
    assert harness.calls == []


def test_it_does_not_hear_the_robot(harness):
    harness.speaking.publish(Bool(data=True))
    harness.wait_until(harness.skill._muted)
    harness.speak()
    assert harness.calls == []
    harness.speaking.publish(Bool(data=False))
    harness.wait_until(lambda: not harness.skill._muted())  # also the margin after it talks
    harness.speak()
    harness.wait_until(lambda: harness.calls)


def test_an_answer_for_listen_is_not_a_call(harness):
    harness.listen.publish(ListenState(state=ListenState.LISTEN_READY))
    harness.wait_until(harness.skill._muted)
    harness.speak()
    assert harness.calls == []


def test_it_only_hears_while_it_is_active(harness):
    assert harness.skill.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    harness.speak()
    assert harness.calls == []
    harness.activate()
    harness.speak()
    harness.wait_until(lambda: harness.calls)


def test_without_the_model_it_does_not_start(monkeypatch):
    monkeypatch.setattr(detect_call_server, 'load_plugin', lambda group, name: 1 / 0)
    rclpy.init()
    skill = DetectCallServer()
    assert skill.trigger_configure() == TransitionCallbackReturn.FAILURE
    skill.destroy_node()
    rclpy.shutdown()
