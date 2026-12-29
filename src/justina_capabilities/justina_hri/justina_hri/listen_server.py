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


"""Listen Skill: turns one utterance into text and, if asked, into an entity."""

import queue
import time

from audio_common_msgs.msg import AudioData
from justina_hri.asr import AsrBackend, Transcript
from justina_hri.audio_sink import AudioSink
from justina_hri.denoise import to_audio
from justina_hri.utterance_segmenter import Utterance, UtteranceSegmenter
from justina_hri.vad import SAMPLE_RATE, SileroVad, VoiceDetector
from justina_hri.vocabulary_matcher import match_yes_no, VocabEntry, VocabularyMatcher
from justina_interfaces.action import Listen
from justina_interfaces.msg import KnowledgeChanged, ListenState
from justina_interfaces.srv import GetVocabulary
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer, load_plugin
import numpy as np
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

BACKEND_GROUP = 'justina_hri.asr_backends'
VOCABULARY_SERVICE = '/knowledge/get_vocabulary'
_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
_POLL_S = 0.1  # how often the goal checks for a cancel while waiting for audio
_SERVICE_TIMEOUT_S = 2.0

_ASR_PARAMETERS = ('device', 'model_gpu', 'model_cpu', 'compute_type', 'download_root',
                   'language', 'beam_size')


class ListenServer(LifecycleNode):
    """Lifecycle node that serves the Listen action; one utterance at a time."""

    def __init__(self, sink: AudioSink, **kwargs) -> None:
        super().__init__('listen', **kwargs)
        self.declare_parameter('backend', 'faster_whisper')
        self.declare_parameter('device', 'auto')  # auto, cuda or cpu
        self.declare_parameter('model_gpu', 'medium')
        self.declare_parameter('model_cpu', 'base.en')
        self.declare_parameter('compute_type', 'int8')
        self.declare_parameter('download_root', '/opt/justina/models/whisper')
        self.declare_parameter('language', 'en')
        self.declare_parameter('beam_size', 1)
        self.declare_parameter('vad_threshold', 0.5)
        self.declare_parameter('min_speech_ms', 120)
        self.declare_parameter('min_silence_ms', 700)
        self.declare_parameter('max_utterance_s', 15.0)
        self.declare_parameter('default_timeout_s', 8.0)
        self.declare_parameter('denoise_strength', 0.7)
        self.declare_parameter('match_threshold', 0.75)
        self.declare_parameter('yes_words', [
            'yes', 'yeah', 'yep', 'correct', 'right', 'sure', 'affirmative'])
        self.declare_parameter('no_words', [
            'no', 'nope', 'wrong', 'incorrect', 'negative', 'not', "isn't"])
        self.declare_parameter('ready_earcon', True)
        self.declare_parameter('earcon_volume', 0.6)
        self.declare_parameter('post_speech_margin_ms', 300)
        self._sink = sink
        self._asr: AsrBackend | None = None
        self._vad: VoiceDetector | None = None
        self._matcher: VocabularyMatcher | None = None
        self._server: LifecycleGatedActionServer | None = None
        self._state_pub = None
        self._vocabulary_client = None
        self._changed_sub = None
        self._audio_sub = None
        self._speaking_sub = None
        self._frames: queue.Queue[np.ndarray] = queue.Queue()
        self._listening = False
        self._speaking = False
        self._muted_until = 0.0

    # Lifecycle ---------------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self._asr = load_plugin(BACKEND_GROUP, self._param('backend'))()
            self._asr.load({name: self._param(name) for name in _ASR_PARAMETERS})
            self._vad = SileroVad()
        except Exception as error:  # a missing model or library; anything goes
            self.get_logger().error(f'configure failed: {error!r}')
            self._release()
            return TransitionCallbackReturn.FAILURE
        self._matcher = VocabularyMatcher(self._param('match_threshold'))
        self._state_pub = self.create_publisher(ListenState, 'listen/state', _LATCHED)
        group = MutuallyExclusiveCallbackGroup()  # answers arrive while a goal runs
        self._vocabulary_client = self.create_client(
            GetVocabulary, VOCABULARY_SERVICE, callback_group=group)
        self._changed_sub = self.create_subscription(
            KnowledgeChanged, '/knowledge/changed',
            lambda changed: self._matcher.forget(changed.kinds), _LATCHED, callback_group=group)
        self._server = LifecycleGatedActionServer(
            self, Listen, 'listen', self._execute, GoalPolicy.REJECT_IF_BUSY)
        self.get_logger().info(f'ready: {self._asr.description}')
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._audio_sub = self.create_subscription(AudioData, 'audio', self._on_audio, 50)
        self._speaking_sub = self.create_subscription(Bool, 'speaking', self._on_speaking,
                                                      _LATCHED)
        self._server.set_active(True)
        self._publish_state(ListenState.IDLE)
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._server.set_active(False)
        self._drop_audio_subscriptions()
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

    def _drop_audio_subscriptions(self) -> None:
        for subscription in (self._audio_sub, self._speaking_sub):
            if subscription is not None:
                self.destroy_subscription(subscription)
        self._audio_sub = self._speaking_sub = None

    def _release(self) -> None:
        if self._server is not None:
            self._server.destroy()
        self._drop_audio_subscriptions()
        if self._changed_sub is not None:
            self.destroy_subscription(self._changed_sub)
        if self._vocabulary_client is not None:
            self.destroy_client(self._vocabulary_client)
        if self._state_pub is not None:
            self.destroy_publisher(self._state_pub)
        if self._asr is not None:
            self._asr.unload()
        self._asr = self._vad = self._matcher = self._server = None
        self._state_pub = self._vocabulary_client = self._changed_sub = None

    # Topics ------------------------------------------------------------------

    def _on_audio(self, message: AudioData) -> None:
        if self._listening and not self._muted():
            self._frames.put(np.frombuffer(message.data, dtype=np.int16))

    def _on_speaking(self, message: Bool) -> None:
        # The robot must not hear itself: Say's voice and a short tail after it.
        self._speaking = message.data
        if not message.data:
            self._muted_until = time.monotonic() + self._param('post_speech_margin_ms') / 1000

    def _muted(self) -> bool:
        return self._speaking or time.monotonic() < self._muted_until

    def _publish_state(self, state: int) -> None:
        self._state_pub.publish(ListenState(state=state))

    # Action ------------------------------------------------------------------

    def _execute(self, goal_handle: ServerGoalHandle) -> Listen.Result:
        goal = goal_handle.request
        result = Listen.Result()
        if goal.mode == Listen.Goal.CLOSED_SET and not self._load_vocabulary(goal.vocabulary_kind):
            self.get_logger().error(
                f'no vocabulary {goal.vocabulary_kind!r} from {VOCABULARY_SERVICE}')
            result.code = Listen.Result.UNAVAILABLE
            goal_handle.abort()
            return result
        try:
            utterance = self._wait_for_utterance(goal_handle, goal)
        finally:
            self._listening = False
        if self._server.should_stop(goal_handle):
            self._publish_state(ListenState.IDLE)
            return self._stop(goal_handle, result)
        if utterance is None:
            result.code = Listen.Result.TIMEOUT
        else:
            self._feedback(goal_handle, Listen.Feedback.TRANSCRIBING, ListenState.TRANSCRIBING)
            audio = to_audio(utterance, self._param('denoise_strength'))
            transcript = self._asr.transcribe(audio, self._hints(goal.vocabulary_kind) or None)
            self._resolve(goal, transcript, result)
            self.get_logger().info(f'heard {result.text!r} -> code {result.code} '
                                   f'{result.entity_id!r} ({result.confidence:.2f})')
        self._publish_state(ListenState.IDLE)
        goal_handle.succeed()  # TIMEOUT and NO_MATCH are answers, not failures
        return result

    def _wait_for_utterance(self, goal_handle: ServerGoalHandle,
                            goal: Listen.Goal) -> Utterance | None:
        """Play the ready sound, then listen; None if nobody spoke in time."""
        segmenter = UtteranceSegmenter(
            self._vad, SAMPLE_RATE, self._param('vad_threshold'),
            goal.min_silence_ms or self._param('min_silence_ms'),
            goal.max_utterance_s or self._param('max_utterance_s'),
            self._param('min_speech_ms'))
        self._publish_state(ListenState.LISTEN_PREPARING)
        self._play_earcon(goal_handle)
        self._frames = queue.Queue()
        self._listening = True
        self._publish_state(ListenState.LISTEN_READY)
        goal_handle.publish_feedback(Listen.Feedback(state=Listen.Feedback.WAITING_SPEECH))
        deadline = time.monotonic() + (goal.timeout_s or self._param('default_timeout_s'))
        while not self._server.should_stop(goal_handle):
            try:
                frame = self._frames.get(timeout=_POLL_S)
            except queue.Empty:
                frame = None
            if frame is not None:
                was_hearing = segmenter.hearing
                utterance = segmenter.push(frame)
                if utterance is not None:
                    return utterance
                if segmenter.hearing and not was_hearing:
                    self._feedback(goal_handle, Listen.Feedback.HEARING, ListenState.HEARING)
            if not segmenter.hearing and time.monotonic() > deadline:
                return None
        return None

    def _play_earcon(self, goal_handle: ServerGoalHandle) -> None:
        """Tell the person to speak now, through Say's speaker if it is open."""
        sample_rate = self._sink.sample_rate
        if not self._param('ready_earcon') or sample_rate == 0:
            return
        tone = earcon(sample_rate, self._param('earcon_volume'))
        self._sink.play(tone, lambda: not self._server.should_stop(goal_handle))
        self._muted_until = time.monotonic() + self._param('post_speech_margin_ms') / 1000

    def _resolve(self, goal: Listen.Goal, transcript: Transcript,
                 result: Listen.Result) -> None:
        result.text = transcript.text
        result.confidence = transcript.confidence
        if goal.mode == Listen.Goal.FREE_TEXT:
            result.code = Listen.Result.OK if transcript.text else Listen.Result.NO_MATCH
            return
        if goal.mode == Listen.Goal.YES_NO:
            match = match_yes_no(
                transcript.text, self._param('yes_words'), self._param('no_words'))
        else:
            match = self._matcher.match(transcript.text, goal.vocabulary_kind)
        if match is None:
            result.code = Listen.Result.NO_MATCH
            return
        result.code = Listen.Result.OK
        result.entity_id = match.entity_id
        result.confidence = match.confidence

    def _feedback(self, goal_handle: ServerGoalHandle, feedback: int, state: int) -> None:
        goal_handle.publish_feedback(Listen.Feedback(state=feedback))
        self._publish_state(state)

    def _stop(self, goal_handle: ServerGoalHandle, result: Listen.Result) -> Listen.Result:
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            if not self._server.is_active:
                result.code = Listen.Result.UNAVAILABLE
            goal_handle.abort()
        return result

    # Knowledge ---------------------------------------------------------------

    def _hints(self, kinds: str) -> str:
        """
        Return the names of one or more kinds ('objects locations').

        They help the recognizer with the words it is about to hear. Without
        them it still works, so a kind that is not there is only a warning.
        """
        missing = [kind for kind in kinds.split() if not self._load_vocabulary(kind)]
        if missing:
            self.get_logger().warning(f'no vocabulary of {missing} to help the recognizer')
        return self._matcher.prompt(kinds.split())

    def _load_vocabulary(self, kind: str) -> bool:
        """Ask the knowledge base for a vocabulary once; /knowledge/changed resets it."""
        if kind in self._matcher:
            return True
        if not self._vocabulary_client.wait_for_service(timeout_sec=_SERVICE_TIMEOUT_S):
            return False
        future = self._vocabulary_client.call_async(GetVocabulary.Request(kind=kind))
        deadline = time.monotonic() + _SERVICE_TIMEOUT_S
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done() or not future.result().entries:
            return False
        self._matcher.update(kind, (
            VocabEntry(entry.id, (entry.display_name, *entry.aliases, entry.id.replace('_', ' ')))
            for entry in future.result().entries))
        return True

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value


def earcon(sample_rate: int, volume: float) -> np.ndarray:
    """Two rising tones, 250 ms in all: the robot's 'go ahead, I am listening'."""
    tones = []
    for frequency in (660.0, 990.0):
        t = np.arange(int(sample_rate * 0.12)) / sample_rate
        envelope = np.minimum(1.0, np.minimum(t, t[-1] - t) / 0.01)  # 10 ms fades
        tones.append(np.sin(2 * np.pi * frequency * t) * envelope)
    tones.insert(1, np.zeros(int(sample_rate * 0.01)))
    return (np.concatenate(tones) * volume * 32767).astype(np.int16)
