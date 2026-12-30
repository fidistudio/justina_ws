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


"""Say Skill: speaks PhraseBank templates or free text through the speaker."""

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from justina_hri.audio_sink import AudioSink
from justina_hri.phrase_bank import PhraseBank
from justina_hri.tts import split_sentences, TtsBackend
from justina_interfaces.action import Say
from justina_interfaces.msg import Said
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer, load_plugin
from rclpy.action.server import ServerGoalHandle
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

BACKEND_GROUP = 'justina_hri.tts_backends'
FALLBACK_KEY = 'fallback'  # said when a template cannot be rendered and there is no text
_SPEAKING_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SayServer(LifecycleNode):
    """Lifecycle node that serves the Say action; one sentence plays at a time."""

    def __init__(self, sink: AudioSink, **kwargs) -> None:
        super().__init__('say', **kwargs)
        self.declare_parameter('backend', 'piper')
        self.declare_parameter('voice_model', '/opt/justina/voices/en_US-lessac-medium.onnx')
        self.declare_parameter('phrases_file', 'phrases_en.yaml')
        self.declare_parameter('audio_device', 'default')
        self.declare_parameter('volume', 1.0)
        self.declare_parameter('length_scale', 1.0)
        self._sink = sink
        self._bank: PhraseBank | None = None
        self._backend: TtsBackend | None = None
        self._synthesizer: ThreadPoolExecutor | None = None
        self._server: LifecycleGatedActionServer | None = None
        self._speaking_pub = None
        self._said_pub = None

    # Lifecycle ---------------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self._bank = PhraseBank.from_yaml(self._phrases_path())
            self._bank.render(FALLBACK_KEY, {})
            self._backend = load_plugin(BACKEND_GROUP, self._param('backend'))()
            self._backend.load({name: self._param(name)
                                for name in ('voice_model', 'volume', 'length_scale')})
            self._backend.synthesize('Hello.')  # warm-up: the first real sentence is fast
        except Exception as error:  # a broken phrases file or voice model; anything goes
            self.get_logger().error(f'configure failed: {error!r}')
            self._release()
            return TransitionCallbackReturn.FAILURE
        self._synthesizer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='tts')
        self._speaking_pub = self.create_publisher(Bool, 'speaking', _SPEAKING_QOS)
        self._said_pub = self.create_publisher(Said, 'said', 10)
        self._server = LifecycleGatedActionServer(
            self, Say, 'say', self._execute, GoalPolicy.QUEUE,
            is_urgent=lambda goal: goal.interrupt)
        self.get_logger().info(f'{len(self._bank)} phrases, voice ready')
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        device = self._param('audio_device')
        try:
            self._sink.start(device, self._backend.sample_rate)
        except Exception as error:  # PortAudio errors have no common base class
            self.get_logger().error(f'AUDIO_DEVICE: cannot open {device!r}: {error!r}')
            return TransitionCallbackReturn.FAILURE
        self._server.set_active(True)
        self._speaking_pub.publish(Bool(data=False))
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._server.set_active(False)
        self._sink.stop()
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return super().on_cleanup(state)

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        if self._server is not None:
            self._server.set_active(False)
        self._sink.stop()
        self._release()
        return super().on_shutdown(state)

    def destroy_node(self) -> None:
        self._release()
        super().destroy_node()

    def _release(self) -> None:
        if self._server is not None:
            self._server.destroy()
        for publisher in (self._speaking_pub, self._said_pub):
            if publisher is not None:
                self.destroy_publisher(publisher)
        if self._synthesizer is not None:
            self._synthesizer.shutdown(cancel_futures=True)
        if self._backend is not None:
            self._backend.unload()
        self._bank = self._backend = self._synthesizer = self._server = None
        self._speaking_pub = self._said_pub = None

    # Action ------------------------------------------------------------------

    def _execute(self, goal_handle: ServerGoalHandle) -> Say.Result:
        result = Say.Result()
        if self._server.should_stop(goal_handle):
            return self._end(goal_handle, result, completed=False)
        text, result.code = self._compose(goal_handle.request)
        self.get_logger().info(f'saying {text!r}')
        sentences = split_sentences(text)
        keep_going = lambda: not self._server.should_stop(goal_handle)  # noqa: E731
        self._speaking_pub.publish(Bool(data=True))
        try:
            spoken = self._speak(sentences, keep_going, goal_handle.publish_feedback)
        finally:
            self._speaking_pub.publish(Bool(data=False))
        result.spoken = ' '.join(spoken)
        return self._end(goal_handle, result, completed=len(spoken) == len(sentences))

    def _speak(self, sentences: list[str], keep_going: Callable[[], bool],
               publish_feedback: Callable[[Say.Feedback], None]) -> list[str]:
        """Play the sentences while the next one is synthesized; return those played."""
        total_chars = sum(map(len, sentences)) or 1
        spoken: list[str] = []
        upcoming = self._synthesize_later(sentences, 0)
        for index, sentence in enumerate(sentences):
            speech = upcoming.result()
            upcoming = self._synthesize_later(sentences, index + 1)
            if not keep_going():
                break
            self._said_pub.publish(Said(stamp=self.get_clock().now().to_msg(),
                                        text=sentence, duration_s=speech.duration_s))
            if not self._sink.play(speech.samples, keep_going):
                break
            spoken.append(sentence)
            done_chars = sum(map(len, spoken))
            publish_feedback(Say.Feedback(progress=done_chars / total_chars))
        return spoken

    def _synthesize_later(self, sentences: list[str], index: int):
        if index >= len(sentences):
            return None
        return self._synthesizer.submit(self._backend.synthesize, sentences[index])

    def _end(self, goal_handle: ServerGoalHandle, result: Say.Result,
             completed: bool) -> Say.Result:
        if completed:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            if not self._server.is_active:
                result.code = Say.Result.UNAVAILABLE
            goal_handle.abort()
        return result

    def _compose(self, goal: Say.Goal) -> tuple[str, int]:
        """Return the text to say and the result code, falling back on errors."""
        if goal.template_key in self._bank:
            # An id of the knowledge base is said as words: orange_juice.
            slots = {pair.key: pair.value.replace('_', ' ') for pair in goal.slots}
            try:
                return self._bank.render(goal.template_key, slots), Say.Result.OK
            except KeyError as error:
                code, reason = Say.Result.MISSING_SLOT, f'missing slot {error}'
        elif not goal.template_key and goal.text.strip():
            return goal.text, Say.Result.OK
        else:
            code, reason = Say.Result.UNKNOWN_TEMPLATE, f'unknown template {goal.template_key!r}'
        self.get_logger().warning(f'{reason}; saying the fallback')
        text = goal.text if goal.text.strip() else self._bank.render(FALLBACK_KEY, {})
        return text, code

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value

    def _phrases_path(self) -> Path:
        path = Path(self._param('phrases_file'))
        if path.is_absolute():
            return path
        return Path(get_package_share_directory('justina_hri')) / 'config' / path
