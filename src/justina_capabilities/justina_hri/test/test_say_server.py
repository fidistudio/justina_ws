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


"""The Say Skill through its lifecycle, with the silent backend and no sound card."""

from pathlib import Path
import threading
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import KeyValue
from justina_hri.audio_sink import AudioSink, NULL_DEVICE
from justina_hri.say_server import SayServer
from justina_interfaces.action import Say
from justina_interfaces.msg import Said
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter

PHRASES = Path(__file__).resolve().parent / 'phrases_test.yaml'
LONG_TEXT = 'This sentence is long enough to be cut while the robot is still saying it.'


def wait_for(future, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not future.done():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)
    return future.result()


class Harness:
    """Say and an action client spinning in a background executor."""

    def __init__(self, **overrides):
        params = {'backend': 'silent', 'audio_device': NULL_DEVICE,
                  'phrases_file': str(PHRASES), **overrides}
        self.sink = AudioSink()
        self.say = SayServer(self.sink, parameter_overrides=[
            Parameter(name, value=value) for name, value in params.items()])
        self.client_node = rclpy.create_node('say_test_client')
        self.client = ActionClient(self.client_node, Say, 'say')
        self.said = []
        self.client_node.create_subscription(Said, 'said', self.said.append, 10)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.say)
        self.executor.add_node(self.client_node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def send(self, **fields):
        return wait_for(self.client.send_goal_async(Say.Goal(**fields)))

    def result(self, goal_handle):
        return wait_for(goal_handle.get_result_async())

    def close(self):
        self.executor.shutdown()
        self.sink.stop()
        self.client.destroy()
        self.client_node.destroy_node()
        self.say.destroy_node()


@pytest.fixture
def harness():
    rclpy.init()
    harness = Harness()
    yield harness
    harness.close()
    rclpy.shutdown()


@pytest.fixture
def active(harness):
    assert harness.say.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert harness.say.trigger_activate() == TransitionCallbackReturn.SUCCESS
    assert harness.client.wait_for_server(timeout_sec=5.0)
    return harness


def test_configure_fails_with_an_unknown_backend():
    rclpy.init()
    harness = Harness(backend='no_such_backend')
    try:
        assert harness.say.trigger_configure() == TransitionCallbackReturn.FAILURE
    finally:
        harness.close()
        rclpy.shutdown()


def test_says_a_template_sentence_by_sentence(active):
    slots = [KeyValue(key='location', value='kitchen')]
    response = active.result(active.send(template_key='plan.goto', slots=slots))
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Say.Result.OK
    assert response.result.spoken == 'I am going to the kitchen. Please follow me.'
    time.sleep(0.1)
    assert [said.text for said in active.said] == [
        'I am going to the kitchen.', 'Please follow me.']
    assert all(said.duration_s > 0.0 for said in active.said)


def test_missing_slot_says_the_text_or_the_fallback(active):
    with_text = active.result(active.send(template_key='greet.person', text='Hello.'))
    assert with_text.result.code == Say.Result.MISSING_SLOT
    assert with_text.result.spoken == 'Hello.'
    without_text = active.result(active.send(template_key='no.such.key'))
    assert without_text.result.code == Say.Result.UNKNOWN_TEMPLATE
    assert without_text.result.spoken == 'Sorry.'


def test_cancel_cuts_the_sentence(active):
    goal_handle = active.send(text=LONG_TEXT)
    time.sleep(0.3)
    wait_for(goal_handle.cancel_goal_async())
    response = active.result(goal_handle)
    assert response.status == GoalStatus.STATUS_CANCELED
    assert response.result.spoken == ''


def test_interrupt_cuts_the_current_sentence_and_the_queue(active):
    first = active.send(text=LONG_TEXT)
    queued = active.send(text=LONG_TEXT)
    time.sleep(0.3)
    urgent = active.send(text='Stop.', interrupt=True)
    assert active.result(first).status == GoalStatus.STATUS_ABORTED
    assert active.result(queued).status == GoalStatus.STATUS_ABORTED
    assert active.result(urgent).result.spoken == 'Stop.'


def test_deactivate_cuts_speech_and_rejects_new_goals(active):
    goal_handle = active.send(text=LONG_TEXT)
    time.sleep(0.3)
    assert active.say.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    response = active.result(goal_handle)
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Say.Result.UNAVAILABLE
    assert not active.send(text='Hello.').accepted
    assert active.say.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
