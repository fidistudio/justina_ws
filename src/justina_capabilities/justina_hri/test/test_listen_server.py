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


"""The Listen Skill through its lifecycle, with a fake recognizer and detector."""

import threading
import time

from action_msgs.msg import GoalStatus
from audio_common_msgs.msg import AudioData
from justina_hri import listen_server
from justina_hri.asr import Transcript
from justina_hri.audio_sink import AudioSink
from justina_hri.listen_server import ListenServer
from justina_hri.vad import WINDOW_SAMPLES
from justina_interfaces.action import Listen
from justina_interfaces.msg import ListenState, VocabularyEntry
from justina_interfaces.srv import GetVocabulary
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

HEARD = 'Go to the fridge, please.'


class FakeAsr:
    description = 'fake'

    def load(self, params):
        pass

    def transcribe(self, audio, prompt):
        assert audio.dtype == np.float32 and len(audio) > 0
        FakeAsr.prompt = prompt
        return Transcript(HEARD, 0.9)

    def unload(self):
        pass


class LoudnessDetector:
    """Speech is anything louder than silence."""

    def probability(self, frame):
        return 1.0 if np.abs(frame).max() > 100 else 0.0

    def reset(self):
        pass


def wait_for(condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)


def done(future):
    wait_for(future.done)
    return future.result()


class Harness:
    """Listen, a fake knowledge base and a client, spinning in the background."""

    def __init__(self, monkeypatch):
        monkeypatch.setattr(listen_server, 'load_plugin', lambda group, name: FakeAsr)
        monkeypatch.setattr(listen_server, 'SileroVad', LoudnessDetector)
        params = {'ready_earcon': False, 'min_silence_ms': 200, 'post_speech_margin_ms': 0}
        self.listen = ListenServer(AudioSink(), parameter_overrides=[
            Parameter(name, value=value) for name, value in params.items()])
        self.peer = rclpy.create_node('listen_test_peer')
        self.client = ActionClient(self.peer, Listen, 'listen')
        self.audio = self.peer.create_publisher(AudioData, 'audio', 50)
        self.states = []
        self.peer.create_subscription(
            ListenState, 'listen/state', lambda message: self.states.append(message.state),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.peer.create_service(GetVocabulary, '/knowledge/get_vocabulary', self._vocabulary)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.listen)
        self.executor.add_node(self.peer)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.listen.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.listen.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.client.wait_for_server(timeout_sec=5.0)

    @staticmethod
    def _vocabulary(request, response):
        if request.kind == 'locations':
            response.entries = [
                VocabularyEntry(id='fridge', display_name='fridge', aliases=['refrigerator']),
                VocabularyEntry(id='white_table', display_name='white table')]
        return response

    def send(self, **fields):
        return done(self.client.send_goal_async(Listen.Goal(**fields)))

    def speak(self, pattern):
        """Publish 32 ms blocks once Listen is ready: 's' loud, '.' silent."""
        wait_for(lambda: ListenState.LISTEN_READY in self.states)
        for char in pattern:
            level = 3000 if char == 's' else 0
            block = np.full(WINDOW_SAMPLES, level, np.int16)
            self.audio.publish(AudioData(data=block.tobytes()))
            time.sleep(0.002)

    def close(self):
        self.executor.shutdown()
        self.client.destroy()
        self.peer.destroy_node()
        self.listen.destroy_node()


@pytest.fixture
def harness(monkeypatch):
    rclpy.init()
    harness = Harness(monkeypatch)
    yield harness
    harness.close()
    rclpy.shutdown()


def test_closed_set_returns_the_entity(harness):
    goal_handle = harness.send(mode=Listen.Goal.CLOSED_SET, vocabulary_kind='locations',
                               timeout_s=5.0)
    harness.speak('.' * 20 + 's' * 20 + '.' * 10)
    response = done(goal_handle.get_result_async())
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Listen.Result.OK
    assert response.result.text == HEARD
    assert response.result.entity_id == 'fridge'
    assert FakeAsr.prompt == 'refrigerator, fridge, white table'
    wait_for(lambda: harness.states[-1] == ListenState.IDLE)
    assert ListenState.HEARING in harness.states
    assert ListenState.TRANSCRIBING in harness.states


def test_free_text_gets_the_names_as_hints(harness):
    goal_handle = harness.send(mode=Listen.Goal.FREE_TEXT, timeout_s=5.0,
                               vocabulary_kind='planets locations')
    harness.speak('.' * 20 + 's' * 20 + '.' * 10)
    response = done(goal_handle.get_result_async())
    assert response.result.code == Listen.Result.OK  # even without the planets
    assert response.result.text == HEARD
    assert response.result.entity_id == ''
    assert FakeAsr.prompt == 'refrigerator, fridge, white table'


def test_nobody_speaks_is_a_timeout(harness):
    goal_handle = harness.send(mode=Listen.Goal.FREE_TEXT, timeout_s=0.5)
    response = done(goal_handle.get_result_async())
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Listen.Result.TIMEOUT


def test_an_unknown_vocabulary_is_unavailable(harness):
    goal_handle = harness.send(mode=Listen.Goal.CLOSED_SET, vocabulary_kind='planets')
    response = done(goal_handle.get_result_async())
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Listen.Result.UNAVAILABLE


def test_one_goal_at_a_time(harness):
    first = harness.send(mode=Listen.Goal.FREE_TEXT, timeout_s=2.0)
    assert not harness.send(mode=Listen.Goal.FREE_TEXT).accepted
    done(first.cancel_goal_async())
    assert done(first.get_result_async()).status == GoalStatus.STATUS_CANCELED


def test_deactivate_stops_listening(harness):
    goal_handle = harness.send(mode=Listen.Goal.FREE_TEXT, timeout_s=5.0)
    wait_for(lambda: ListenState.LISTEN_READY in harness.states)
    assert harness.listen.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    response = done(goal_handle.get_result_async())
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Listen.Result.UNAVAILABLE
    assert not harness.send(mode=Listen.Goal.FREE_TEXT).accepted
