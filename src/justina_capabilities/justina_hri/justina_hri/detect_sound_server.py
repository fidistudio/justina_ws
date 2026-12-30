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

"""DetectSound Skill: waits for a known sound, such as the doorbell."""

from pathlib import Path
import queue
import time

from audio_common_msgs.msg import AudioData
from justina_hri.sound_classifier import SOUND_SAMPLES, SoundClassifier, YamNet
from justina_interfaces.action import DetectSound
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer
import numpy as np
from rclpy.action.server import ServerGoalHandle
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn

_POLL_S = 0.1  # how often the goal checks for a cancel while waiting for audio
_HOP_SAMPLES = 2560  # 160 ms: new audio between two looks at the last second


class DetectSoundServer(LifecycleNode):
    """Lifecycle node that serves the DetectSound action; a new goal takes the place."""

    def __init__(self, **kwargs) -> None:
        super().__init__('detect_sound', **kwargs)
        self.declare_parameter('model', '')
        # The classes of the model that count as each sound_class of the goal.
        self.declare_parameter('doorbell', ['Doorbell', 'Ding-dong', 'Ding', 'Chime', 'Bell'])
        self.declare_parameter('knock', ['Knock', 'Tap', 'Thump, thud', 'Door'])
        self.declare_parameter('min_score', 0.2)
        self.declare_parameter('default_timeout_s', 30.0)
        self._classifier: SoundClassifier | None = None
        self._sounds: dict[str, list[int]] = {}  # the indices of the classes of each sound
        self._server: LifecycleGatedActionServer | None = None
        self._audio_sub = None
        self._blocks: queue.Queue[np.ndarray] | None = None  # of the goal that runs

    # Lifecycle ---------------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self._classifier = YamNet(Path(self._param('model')))
            self._sounds = {
                sound: [self._classifier.classes.index(name) for name in self._param(sound)]
                for sound in ('doorbell', 'knock')}
        except Exception as error:  # a missing model or class; anything goes
            self.get_logger().error(
                f'configure failed: {error!r}. Is the model there? (README, DetectSound)')
            self._release()
            return TransitionCallbackReturn.FAILURE
        self._server = LifecycleGatedActionServer(
            self, DetectSound, 'detect_sound', self._execute, GoalPolicy.PREEMPT)
        self.get_logger().info('ready')
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._audio_sub = self.create_subscription(AudioData, 'audio', self._on_audio, 50)
        self._server.set_active(True)
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._server.set_active(False)
        self._drop_audio()
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return super().on_cleanup(state)

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return super().on_shutdown(state)

    def destroy_node(self) -> None:
        self._release()
        super().destroy_node()

    def _drop_audio(self) -> None:
        if self._audio_sub is not None:
            self.destroy_subscription(self._audio_sub)
            self._audio_sub = None

    def _release(self) -> None:
        if self._server is not None:
            self._server.destroy()
        self._drop_audio()
        self._server = self._classifier = None

    # Action ------------------------------------------------------------------

    def _on_audio(self, message: AudioData) -> None:
        blocks = self._blocks
        if blocks is not None:
            blocks.put(np.frombuffer(message.data, dtype=np.int16))

    def _execute(self, goal_handle: ServerGoalHandle) -> DetectSound.Result:
        goal = goal_handle.request
        result = DetectSound.Result(code=DetectSound.Result.UNAVAILABLE)
        if goal.sound_class not in self._sounds:
            self.get_logger().error(
                f'unknown sound {goal.sound_class!r}: it knows {list(self._sounds)}')
            goal_handle.abort()
            return result
        blocks = self._blocks = queue.Queue()  # only what sounds from now on
        try:
            score = self._wait_for(self._sounds[goal.sound_class], blocks, goal_handle)
        finally:
            if self._blocks is blocks:
                self._blocks = None
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result
        if self._server.should_stop(goal_handle):
            goal_handle.abort()
            return result
        result.code = DetectSound.Result.TIMEOUT
        if score is not None:
            result.code = DetectSound.Result.DETECTED
            result.stamp = self.get_clock().now().to_msg()
            result.score = score
            self.get_logger().info(f'heard the {goal.sound_class} ({score:.2f})')
        goal_handle.succeed()  # TIMEOUT is an answer, not a failure
        return result

    def _wait_for(self, classes: list[int], blocks: queue.Queue[np.ndarray],
                  goal_handle: ServerGoalHandle) -> float | None:
        """Return the score of the sound once it is heard; None if the time is over."""
        heard = np.zeros(SOUND_SAMPLES, np.int16)  # silence, to answer before a second
        new_samples = 0
        deadline = time.monotonic() + (
            goal_handle.request.timeout_s or self._param('default_timeout_s'))
        while time.monotonic() < deadline and not self._server.should_stop(goal_handle):
            try:
                block = blocks.get(timeout=_POLL_S)
            except queue.Empty:
                continue
            heard = np.concatenate([heard, block])[-SOUND_SAMPLES:]
            new_samples += len(block)
            if new_samples < _HOP_SAMPLES:
                continue
            new_samples = 0
            score = float(self._classifier.scores(heard)[classes].max())
            if score >= self._param('min_score'):
                return score
        return None

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value
