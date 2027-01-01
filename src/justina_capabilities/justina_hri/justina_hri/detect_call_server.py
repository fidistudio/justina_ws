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

"""DetectCall Skill: tells when somebody calls the robot, by its name or 'excuse me'."""

import queue
import threading
import time

from audio_common_msgs.msg import AudioData
from justina_hri.asr import AsrBackend
from justina_hri.denoise import to_audio
from justina_hri.utterance_segmenter import UtteranceSegmenter
from justina_hri.vad import SAMPLE_RATE, SileroVad, VoiceDetector
from justina_hri.vocabulary_matcher import match_phrase
from justina_interfaces.msg import Attention, ListenState
from justina_skill_utils import load_plugin
import numpy as np
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

BACKEND_GROUP = 'justina_hri.asr_backends'
_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

_ASR_PARAMETERS = ('device', 'model_gpu', 'model_cpu', 'compute_type', 'download_root',
                   'language', 'beam_size', 'max_new_tokens')


class DetectCallServer(LifecycleNode):
    """
    Lifecycle node that publishes /hri/attention while it is active.

    It has no action, because nobody asks for a call. It cuts the audio into phrases as
    Listen does, and looks for its own phrases in what a small Whisper understands. While
    the robot talks, or Listen waits for an answer, it does not hear.
    """

    def __init__(self, **kwargs) -> None:
        super().__init__('detect_call', **kwargs)
        self.declare_parameter('phrases', ['justina', 'excuse me', 'hey robot', 'hello robot'])
        self.declare_parameter('hint', 'Justina, excuse me, hey robot, Justina.')
        self.declare_parameter('match_threshold', 0.8)
        self.declare_parameter('backend', 'faster_whisper')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('model_gpu', 'base.en')
        self.declare_parameter('model_cpu', 'base.en')
        self.declare_parameter('compute_type', 'int8')
        self.declare_parameter('download_root', '/opt/justina/models/whisper')
        self.declare_parameter('language', 'en')
        self.declare_parameter('beam_size', 1)
        self.declare_parameter('max_new_tokens', 32)
        self.declare_parameter('vad_threshold', 0.5)
        self.declare_parameter('min_speech_ms', 120)
        self.declare_parameter('min_silence_ms', 400)
        self.declare_parameter('max_utterance_s', 4.0)
        self.declare_parameter('post_speech_margin_ms', 300)
        self._asr: AsrBackend | None = None
        self._vad: VoiceDetector | None = None
        self._attention_pub = None
        self._inputs = []
        self._worker: threading.Thread | None = None
        self._blocks: queue.SimpleQueue[np.ndarray | None] = queue.SimpleQueue()
        self._speaking = False
        self._listening = False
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
        self._attention_pub = self.create_publisher(Attention, 'attention', 1)
        self.get_logger().info(f'ready: {self._asr.description}')
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._blocks = queue.SimpleQueue()
        self._worker = threading.Thread(target=self._watch, args=(self._blocks,), daemon=True)
        self._worker.start()
        self._inputs = [
            self.create_subscription(AudioData, 'audio', self._on_audio, 50),
            self.create_subscription(Bool, 'speaking', self._on_speaking, _LATCHED),
            self.create_subscription(ListenState, 'listen/state', self._on_listen, _LATCHED)]
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._stop_watching()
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

    def _stop_watching(self) -> None:
        for subscription in self._inputs:
            self.destroy_subscription(subscription)
        self._inputs = []
        if self._worker is not None:
            self._blocks.put(None)
            self._worker.join()
            self._worker = None

    def _release(self) -> None:
        self._stop_watching()
        if self._attention_pub is not None:
            self.destroy_publisher(self._attention_pub)
        if self._asr is not None:
            self._asr.unload()
        self._attention_pub = self._asr = self._vad = None

    # Topics ------------------------------------------------------------------

    def _on_audio(self, message: AudioData) -> None:
        block = np.frombuffer(message.data, dtype=np.int16)
        # Silence, and not nothing, so that what was said before ends there.
        self._blocks.put(np.zeros_like(block) if self._muted() else block)

    def _on_speaking(self, message: Bool) -> None:
        self._speaking = message.data
        if not message.data:
            self._muted_until = time.monotonic() + self._param('post_speech_margin_ms') / 1000

    def _on_listen(self, message: ListenState) -> None:
        self._listening = message.state != ListenState.IDLE

    def _muted(self) -> bool:
        return self._speaking or self._listening or time.monotonic() < self._muted_until

    # Calls -------------------------------------------------------------------

    def _watch(self, blocks: queue.SimpleQueue[np.ndarray | None]) -> None:
        """Look for a call in every phrase, in its own thread, until a None."""
        segmenter = UtteranceSegmenter(
            self._vad, SAMPLE_RATE, self._param('vad_threshold'), self._param('min_silence_ms'),
            self._param('max_utterance_s'), self._param('min_speech_ms'))
        hint = self._param('hint')  # without it, 'Justina' easily becomes 'just dinner'
        while (block := blocks.get()) is not None:
            utterance = segmenter.push(block)
            if utterance is not None:
                # Without cleaning the noise: it takes as long as Whisper.
                audio = to_audio(utterance, 0.0)
                self._look_for_call(self._asr.transcribe(audio, hint).text)

    def _look_for_call(self, text: str) -> None:
        match = match_phrase(text, self._param('phrases'), self._param('match_threshold'))
        if match is None:
            self.get_logger().info(f'heard {text!r}: not a call')
            return
        self.get_logger().info(f'somebody calls: {text!r} ({match.confidence:.2f})')
        self._attention_pub.publish(Attention(
            stamp=self.get_clock().now().to_msg(), phrase=match.entity_id,
            score=match.confidence))

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value
