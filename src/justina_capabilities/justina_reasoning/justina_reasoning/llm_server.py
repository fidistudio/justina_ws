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

"""The llm_server node: Interpret and AskImage, answered by the local language model."""

from datetime import datetime
import json
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from justina_interfaces.action import AskImage, Interpret
from justina_interfaces.msg import KnowledgeChanged
from justina_interfaces.srv import GetVocabulary
from justina_reasoning.answerer import Answerer
from justina_reasoning.llm_backend import Generation, LlmBackend, LlmError
from justina_reasoning.planner import Planner
from justina_reasoning.vocabulary import Entity, Vocabulary
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer, load_plugin
import numpy as np
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.logging import get_logging_directory
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image

BACKEND_GROUP = 'justina_reasoning.llm_backends'
VOCABULARY_SERVICE = '/knowledge/get_vocabulary'
_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
_SERVICE_TIMEOUT_S = 2.0

_BACKEND_PARAMETERS = ('server_path', 'model_path', 'vision_model_path', 'context_tokens',
                       'gpu_layers', 'load_timeout_s', 'request_timeout_s')


class LlmServer(LifecycleNode):
    """Lifecycle node that owns the language model; one answer at a time."""

    def __init__(self, **kwargs) -> None:
        super().__init__('llm_server', **kwargs)
        self.declare_parameter('backend', 'llama_cpp')
        self.declare_parameter('server_path', '/opt/justina/llama.cpp/llama-server')
        self.declare_parameter('model_path', '/opt/justina/models/llm/Qwen3.5-4B-Q4_K_M.gguf')
        self.declare_parameter(
            'vision_model_path', '/opt/justina/models/llm/Qwen3.5-4B-mmproj-F16.gguf')
        self.declare_parameter('context_tokens', 4096)
        self.declare_parameter('gpu_layers', 'all')
        self.declare_parameter('load_timeout_s', 50.0)
        self.declare_parameter('request_timeout_s', 60.0)
        self.declare_parameter('min_similarity', 0.85)
        self._backend: LlmBackend | None = None
        self._planner: Planner | None = None
        self._answerer: Answerer | None = None
        self._vocabulary: Vocabulary | None = None
        self._interpret_server: LifecycleGatedActionServer | None = None
        self._ask_image_server: LifecycleGatedActionServer | None = None
        self._answering = threading.Lock()  # both Actions use the same model
        self._vocabulary_client = None
        self._changed_sub = None

    # Lifecycle ---------------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self._backend = load_plugin(BACKEND_GROUP, self._param('backend'))()
            self._backend.load({
                'log_file': get_logging_directory() / 'llama_server.log',
                **{name: self._param(name) for name in _BACKEND_PARAMETERS}})
            prompts_dir = Path(get_package_share_directory('justina_reasoning')) / 'prompts'
            self._planner = Planner(self._backend, prompts_dir, self._param('min_similarity'))
            self._answerer = Answerer(self._backend, prompts_dir)
        except Exception as error:  # a missing model or program; anything goes
            self.get_logger().error(f'configure failed: {error}')
            self._release()
            return TransitionCallbackReturn.FAILURE
        group = MutuallyExclusiveCallbackGroup()  # answers arrive while a goal runs
        self._vocabulary_client = self.create_client(
            GetVocabulary, VOCABULARY_SERVICE, callback_group=group)
        self._changed_sub = self.create_subscription(
            KnowledgeChanged, '/knowledge/changed', self._forget_vocabulary, _LATCHED,
            callback_group=group)
        self._interpret_server = LifecycleGatedActionServer(
            self, Interpret, 'interpret', self._execute_interpret, GoalPolicy.QUEUE)
        self._ask_image_server = LifecycleGatedActionServer(
            self, AskImage, 'ask_image', self._execute_ask_image, GoalPolicy.QUEUE)
        self.get_logger().info(f'ready: {self._backend.description}')
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._interpret_server.set_active(True)
        self._ask_image_server.set_active(True)
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._interpret_server.set_active(False)
        self._ask_image_server.set_active(False)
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

    def _release(self) -> None:
        for server in (self._interpret_server, self._ask_image_server):
            if server is not None:
                server.destroy()
        if self._changed_sub is not None:
            self.destroy_subscription(self._changed_sub)
        if self._vocabulary_client is not None:
            self.destroy_client(self._vocabulary_client)
        if self._backend is not None:
            self._backend.unload()
        self._backend = self._planner = self._answerer = self._vocabulary = None
        self._interpret_server = self._ask_image_server = None
        self._vocabulary_client = self._changed_sub = None

    # Actions -----------------------------------------------------------------

    def _execute_interpret(self, goal_handle: ServerGoalHandle) -> Interpret.Result:
        result = Interpret.Result(code=Interpret.Result.UNAVAILABLE)
        with self._answering:
            if not self._interpret_server.should_stop(goal_handle):
                try:
                    result = self._interpret(goal_handle.request)
                except (LlmError, LookupError, ValueError) as error:
                    self.get_logger().error(f'cannot interpret: {error}')
        # UNSUPPORTED and UNKNOWN_ENTITY are answers, not failures.
        _finish(goal_handle, self._interpret_server,
                has_answer=result.code != Interpret.Result.UNAVAILABLE)
        return result

    def _execute_ask_image(self, goal_handle: ServerGoalHandle) -> AskImage.Result:
        result = AskImage.Result(code=AskImage.Result.UNAVAILABLE)
        with self._answering:
            if not self._ask_image_server.should_stop(goal_handle):
                try:
                    result = self._ask_image(goal_handle.request)
                except (LlmError, ValueError) as error:
                    self.get_logger().error(f'cannot answer about the image: {error}')
        _finish(goal_handle, self._ask_image_server,
                has_answer=result.code != AskImage.Result.UNAVAILABLE)
        return result

    def _interpret(self, goal: Interpret.Goal) -> Interpret.Result:
        match goal.mode:
            case Interpret.Goal.PLAN:
                result = self._planner.plan(
                    goal.text, json.loads(goal.task_schema_json), self._load_vocabulary())
                generation = self._planner.last_generation
            case Interpret.Goal.AMEND:
                result = self._planner.amend(
                    goal.text, goal.current_plan, json.loads(goal.task_schema_json),
                    self._load_vocabulary())
                generation = self._planner.last_generation
            case Interpret.Goal.ANSWER:
                result = Interpret.Result(
                    code=Interpret.Result.OK,
                    answer=self._answerer.answer(goal.text, datetime.now()))
                generation = self._answerer.last_generation
            case _:
                raise ValueError(f'mode {goal.mode} is not implemented yet')
        self._log(f'{goal.text!r} -> code {result.code} {result.explanation!r}', generation)
        return result

    def _ask_image(self, goal: AskImage.Goal) -> AskImage.Result:
        answer = self._answerer.answer_about(_to_jpeg(goal.image), goal.question)
        self._log(f'image of {goal.image.width}x{goal.image.height}, '
                  f'{" ".join(goal.question.split())!r} ->', self._answerer.last_generation)
        return AskImage.Result(code=AskImage.Result.OK, answer=answer)

    def _log(self, what: str, generation: Generation) -> None:
        self.get_logger().info(
            f'{what} {generation.text} ({generation.seconds:.2f} s, '
            f'{generation.prompt_tokens} + {generation.tokens} tokens)')

    # Knowledge ---------------------------------------------------------------

    def _forget_vocabulary(self, _changed: KnowledgeChanged) -> None:
        self._vocabulary = None

    def _load_vocabulary(self) -> Vocabulary:
        """Ask the knowledge base for its names once; /knowledge/changed resets them."""
        vocabulary = self._vocabulary
        if vocabulary is None:
            objects = self._get_entries('objects')
            categories = sorted({entry.category for entry in objects if entry.category})
            vocabulary = {
                'location': _entities(self._get_entries('locations') + self._get_entries('rooms')),
                'object': _entities(objects) + tuple(
                    Entity(category, (category,)) for category in categories),
                'person': _entities(self._get_entries('persons')),
            }
            self._vocabulary = vocabulary
        return vocabulary

    def _get_entries(self, kind: str) -> list:
        if not self._vocabulary_client.wait_for_service(timeout_sec=_SERVICE_TIMEOUT_S):
            raise LookupError(f'{VOCABULARY_SERVICE} is not there')
        future = self._vocabulary_client.call_async(GetVocabulary.Request(kind=kind))
        deadline = time.monotonic() + _SERVICE_TIMEOUT_S
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise LookupError(f'{VOCABULARY_SERVICE} did not answer')
        return list(future.result().entries)

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value


def _finish(goal_handle: ServerGoalHandle, server: LifecycleGatedActionServer,
            has_answer: bool) -> None:
    """End a goal; an answer in progress is not interrupted, as it takes about a second."""
    if goal_handle.is_cancel_requested:
        goal_handle.canceled()
    elif has_answer and not server.should_stop(goal_handle):
        goal_handle.succeed()
    else:
        goal_handle.abort()


def _to_jpeg(image: Image) -> bytes:
    """Encode a color image; ValueError if there is none."""
    if image.encoding not in ('rgb8', 'bgr8') or not image.data:
        raise ValueError(f'no color image: {image.width}x{image.height} {image.encoding!r}')
    rows = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
    pixels = rows[:, :image.width * 3].reshape(image.height, image.width, 3)
    if image.encoding == 'rgb8':
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    _, jpeg = cv2.imencode('.jpg', pixels)
    return jpeg.tobytes()


def _entities(entries: list) -> tuple[Entity, ...]:
    return tuple(Entity(entry.id, (entry.display_name, *entry.aliases)) for entry in entries)
