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

"""The Interpret and AskImage Skills through its lifecycle, with a scripted model."""

from datetime import datetime
import json
import threading
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import KeyValue
from justina_interfaces.action import AskImage, Interpret
from justina_interfaces.msg import KnowledgeChanged, PlannedTask, VocabularyEntry
from justina_interfaces.srv import GetVocabulary
from justina_reasoning import llm_server
from justina_reasoning.llm_backend import LlmError
from justina_reasoning.llm_server import LlmServer
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image

ENTRIES = {
    'locations': [VocabularyEntry(id='white_table', display_name='white table')],
    'rooms': [VocabularyEntry(id='lab', display_name='lab', aliases=['laboratory'])],
    'objects': [VocabularyEntry(id='coke', display_name='coke', category='drinks')],
    'persons': [VocabularyEntry(id='Alex', display_name='Alex')]}


def done(future):
    deadline = time.monotonic() + 10.0
    while not future.done():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)
    return future.result()


class Harness:
    """llm_server, a fake knowledge base and a client, spinning in the background."""

    def __init__(self, monkeypatch, llm, tools):
        monkeypatch.setattr(llm_server, 'load_plugin', lambda group, name: lambda: llm)
        self.schema = json.dumps(tools)
        self.vocabulary_calls = 0
        self.server = LlmServer()
        self.peer = rclpy.create_node('llm_test_peer')
        self.client = ActionClient(self.peer, Interpret, 'interpret')
        self.image_client = ActionClient(self.peer, AskImage, 'ask_image')
        self.changed = self.peer.create_publisher(
            KnowledgeChanged, '/knowledge/changed',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.peer.create_service(GetVocabulary, '/knowledge/get_vocabulary', self._vocabulary)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.server)
        self.executor.add_node(self.peer)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.server.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.server.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.client.wait_for_server(timeout_sec=5.0)
        assert self.image_client.wait_for_server(timeout_sec=5.0)

    def _vocabulary(self, request, response):
        self.vocabulary_calls += 1
        response.entries = ENTRIES[request.kind]
        return response

    def ask(self, text='...', **fields):
        goal = Interpret.Goal(text=text, task_schema_json=self.schema, **fields)
        goal_handle = done(self.client.send_goal_async(goal))
        assert goal_handle.accepted
        return done(goal_handle.get_result_async())

    def ask_image(self, image):
        goal = AskImage.Goal(image=image, question='What is it?')
        return done(done(self.image_client.send_goal_async(goal)).get_result_async())

    def close(self):
        self.executor.shutdown()
        self.client.destroy()
        self.image_client.destroy()
        self.peer.destroy_node()
        self.server.destroy_node()


@pytest.fixture
def harness(monkeypatch, llm, tools):
    rclpy.init()
    harness = Harness(monkeypatch, llm, tools)
    yield harness
    harness.close()
    rclpy.shutdown()


def test_plan(harness, llm):
    llm.will_plan(
        {'task': 'BringObject', 'object': 'drinks', 'destination': 'white table', 'source': None},
        {'task': 'GoTo', 'location': 'laboratory'})  # a category and a room
    answer = harness.ask('put a drink on the white table and go to the laboratory')
    assert answer.status == GoalStatus.STATUS_SUCCEEDED
    assert answer.result.code == Interpret.Result.OK
    assert [arg.value for task in answer.result.plan for arg in task.args] == [
        'drinks', 'white_table', 'lab']
    messages, _schema = llm.requests[0]
    assert messages[-1]['content'] == 'put a drink on the white table and go to the laboratory'


def test_an_unknown_name_is_an_answer(harness, llm):
    llm.will_plan({'task': 'GoTo', 'location': 'bathroom'})
    answer = harness.ask()
    assert answer.status == GoalStatus.STATUS_SUCCEEDED
    assert answer.result.code == Interpret.Result.UNKNOWN_ENTITY
    assert answer.result.explanation == 'bathroom'


def test_vocabulary_is_asked_again_only_when_it_changes(harness, llm):
    llm.will_plan({'task': 'GoTo', 'location': 'lab'})
    harness.ask()
    harness.ask()
    assert harness.vocabulary_calls == len(ENTRIES)
    harness.changed.publish(KnowledgeChanged())
    deadline = time.monotonic() + 5.0
    while harness.server._vocabulary is not None:
        assert time.monotonic() < deadline, 'the change did not arrive'
        time.sleep(0.01)
    harness.ask()
    assert harness.vocabulary_calls == 2 * len(ENTRIES)


def test_model_errors_abort(harness, llm, monkeypatch):
    def fail(*_args):
        raise LlmError('no answer')

    monkeypatch.setattr(llm, 'generate', fail)
    answer = harness.ask()
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert answer.result.code == Interpret.Result.UNAVAILABLE


def test_answer_knows_the_date(harness, llm):
    llm.answer = '{"answer": "Today is Monday."}'
    answer = harness.ask('what day it is', mode=Interpret.Goal.ANSWER)
    assert answer.status == GoalStatus.STATUS_SUCCEEDED
    assert answer.result.answer == 'Today is Monday.'
    messages, _schema = llm.requests[0]
    assert str(datetime.now().year) in messages[0]['content']


def test_amend(harness, llm):
    llm.answer = '{"change": "location", "from": "white table", "to": "laboratory"}'
    plan = [PlannedTask(task='GoTo', args=[KeyValue(key='location', value='white_table')])]
    answer = harness.ask(
        'go to the laboratory instead', mode=Interpret.Goal.AMEND, current_plan=plan)
    assert answer.status == GoalStatus.STATUS_SUCCEEDED
    assert answer.result.code == Interpret.Result.OK
    assert answer.result.patch.new_value == 'lab'


def test_extract_is_not_implemented(harness):
    answer = harness.ask(mode=Interpret.Goal.EXTRACT)
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert answer.result.code == Interpret.Result.UNAVAILABLE


def test_answers_about_an_image(harness, llm):
    llm.answer = '{"answer": "a red cup"}'
    answer = harness.ask_image(
        Image(height=2, width=2, step=6, encoding='rgb8', data=bytes(12)))
    assert answer.status == GoalStatus.STATUS_SUCCEEDED
    assert (answer.result.code, answer.result.answer) == (AskImage.Result.OK, 'a red cup')
    (_system, user), _schema = llm.requests[0]
    image, question = user['content']
    assert image['image_url']['url'].startswith('data:image/jpeg;base64,')
    assert question['text'] == 'What is it?'


def test_without_an_image_there_is_no_answer(harness, llm):
    answer = harness.ask_image(Image())
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert answer.result.code == AskImage.Result.UNAVAILABLE
    assert not llm.requests


def test_cleanup_frees_the_model(harness, llm):
    assert harness.server.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    assert llm.is_loaded
    assert harness.server.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    assert not llm.is_loaded
