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

"""The DetectSound Skill through its lifecycle, with a fake classifier."""

import threading
import time

from action_msgs.msg import GoalStatus
from audio_common_msgs.msg import AudioData
from justina_hri import detect_sound_server
from justina_hri.detect_sound_server import DetectSoundServer
from justina_hri.sound_classifier import SOUND_SAMPLES
from justina_interfaces.action import DetectSound
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn

Result = DetectSound.Result


class FakeClassifier:
    """A loud second is a bell, and a not so loud one a tap."""

    classes = ('Speech', 'Doorbell', 'Ding-dong', 'Ding', 'Chime', 'Bell', 'Knock', 'Tap',
               'Thump, thud', 'Door')

    def __init__(self, model_path):
        pass

    def scores(self, audio):
        assert len(audio) == SOUND_SAMPLES
        scores = np.zeros(len(self.classes))
        level = np.abs(audio).max()
        if level > 1000:
            scores[self.classes.index('Bell' if level > 5000 else 'Tap')] = 0.9
        return scores


def done(future, timeout_s=10.0):
    deadline = time.monotonic() + timeout_s
    while not future.done():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)
    return future.result()


class Harness:
    """The active Skill, a microphone and a client, spinning in the background."""

    def __init__(self):
        self.skill = DetectSoundServer()
        self.peer = rclpy.create_node('peer')
        self.client = ActionClient(self.peer, DetectSound, 'detect_sound')
        self.level = 0
        microphone = self.peer.create_publisher(AudioData, 'audio', 50)
        self.peer.create_timer(0.01, lambda: microphone.publish(
            AudioData(data=np.full(512, self.level, np.int16).tobytes())))
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.skill)
        self.executor.add_node(self.peer)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.skill.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.skill.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.client.wait_for_server(timeout_sec=5.0)

    def send(self, sound='doorbell', timeout_s=5.0):
        goal = DetectSound.Goal(sound_class=sound, timeout_s=timeout_s)
        return done(self.client.send_goal_async(goal))

    def close(self):
        self.executor.shutdown()
        self.client.destroy()
        self.peer.destroy_node()
        self.skill.destroy_node()


@pytest.fixture
def harness(monkeypatch):
    monkeypatch.setattr(detect_sound_server, 'YamNet', FakeClassifier)
    rclpy.init()
    harness = Harness()
    yield harness
    harness.close()
    rclpy.shutdown()


def test_the_doorbell_is_detected(harness):
    handle = harness.send()
    harness.level = 8000
    answer = done(handle.get_result_async())
    assert (answer.status, answer.result.code) == (GoalStatus.STATUS_SUCCEEDED, Result.DETECTED)
    assert answer.result.score == pytest.approx(0.9)


@pytest.mark.parametrize('sound, level', [('doorbell', 0), ('doorbell', 2000), ('knock', 8000)])
def test_another_sound_is_a_timeout(harness, sound, level):
    harness.level = level
    answer = done(harness.send(sound, timeout_s=0.7).get_result_async())
    assert (answer.status, answer.result.code) == (GoalStatus.STATUS_SUCCEEDED, Result.TIMEOUT)


def test_a_sound_that_it_does_not_know_is_an_error(harness):
    answer = done(harness.send('siren').get_result_async())
    assert (answer.status, answer.result.code) == (
        GoalStatus.STATUS_ABORTED, Result.UNAVAILABLE)


def test_a_goal_can_be_canceled(harness):
    handle = harness.send()
    done(handle.cancel_goal_async())
    assert done(handle.get_result_async()).status == GoalStatus.STATUS_CANCELED


def test_a_new_goal_takes_the_place_of_the_other(harness):
    first = harness.send('knock')
    second = harness.send('doorbell')
    assert done(first.get_result_async()).status == GoalStatus.STATUS_ABORTED
    harness.level = 8000
    assert done(second.get_result_async()).result.code == Result.DETECTED


def test_without_the_model_it_does_not_start():
    rclpy.init()
    skill = DetectSoundServer()
    assert skill.trigger_configure() == TransitionCallbackReturn.FAILURE
    skill.destroy_node()
    rclpy.shutdown()
