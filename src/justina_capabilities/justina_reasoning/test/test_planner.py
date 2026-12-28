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

"""The planner with a scripted model: the prompt it sends and how it reads the answer."""

import json
from pathlib import Path

from justina_interfaces.action import Interpret
from justina_reasoning.planner import Planner
from justina_reasoning.prompt_builder import plan_schema, PromptBuilder
import pytest

PROMPTS = Path(__file__).resolve().parents[1] / 'prompts'


@pytest.fixture
def planner(llm):
    return Planner(llm, PROMPTS, min_similarity=0.85)


def args_of(task):
    return {arg.key: arg.value for arg in task.args}


def test_plan_has_the_ids_of_the_knowledge_base(planner, llm, tools, vocabulary):
    llm.will_plan(
        {'task': 'BringObject', 'object': 'coca cola', 'destination': 'the table', 'source': None},
        {'task': 'GoTo', 'location': 'refrigerator'})
    result = planner.plan('take the coca cola to the table...', tools, vocabulary)
    assert result.code == Interpret.Result.OK
    assert [task.task for task in result.plan] == ['BringObject', 'GoTo']
    assert args_of(result.plan[0]) == {'object': 'coke', 'destination': 'white_table'}
    assert args_of(result.plan[1]) == {'location': 'fridge'}


def test_unknown_name_is_reported(planner, llm, tools, vocabulary):
    llm.will_plan({'task': 'GoTo', 'location': 'fridge'},
                  {'task': 'GoTo', 'location': 'the kitchen; table'})
    result = planner.plan('go to...', tools, vocabulary)
    assert result.code == Interpret.Result.UNKNOWN_ENTITY
    assert result.explanation == 'kitchen table'  # plain words, fit for a slot of Say
    assert not result.plan


def test_unsupported_spoils_the_plan(planner, llm, tools, vocabulary):
    llm.will_plan({'task': 'GoTo', 'location': 'fridge'},
                  {'task': 'Unsupported', 'reason': 'clean the windows'})
    result = planner.plan('go to the fridge and clean the windows', tools, vocabulary)
    assert result.code == Interpret.Result.UNSUPPORTED
    assert result.explanation == 'clean the windows'
    assert not result.plan


def test_finish_is_only_an_answer_alone(planner, llm, tools, vocabulary):
    llm.will_plan({'task': 'Finish'})
    assert planner.plan('no, thanks', tools, vocabulary).code == Interpret.Result.FINISHED
    llm.will_plan({'task': 'GoTo', 'location': 'fridge'}, {'task': 'Finish'})
    result = planner.plan('go to the fridge and that is all', tools, vocabulary)
    assert [task.task for task in result.plan] == ['GoTo']


@pytest.mark.parametrize('answer', [
    '{"plan": [{"task": "GoTo", "loca',  # cut
    '{"plan": [{"task": "GoTo", "location": "null"}]}'])
def test_parse_error(planner, llm, tools, vocabulary, answer):
    llm.answer = answer
    result = planner.plan('go', tools, vocabulary)
    assert result.code == Interpret.Result.PARSE_ERROR


def test_order_goes_last_and_the_rest_does_not_change(tools, vocabulary):
    prompts = PromptBuilder(PROMPTS)
    first = prompts.plan_messages('go to the desk', tools, vocabulary)
    second = prompts.plan_messages('go to the fridge', tools, vocabulary)
    assert first[:-1] == second[:-1]  # the backend reads this part only once
    assert first[-1] == {'role': 'user', 'content': 'go to the desk'}


def test_prompt_has_tasks_names_and_examples(tools, vocabulary):
    messages = PromptBuilder(PROMPTS).plan_messages('...', tools, vocabulary)
    system = messages[0]['content']
    assert 'BringObject(object, destination, source (optional)): Do BringObject.' in system
    assert 'white table (table)' in system
    assert messages[1]['content'] == 'go to the entrance'
    assert json.loads(messages[4]['content'])['plan'] == [
        {'task': 'BringObject', 'object': 'coke', 'destination': 'desk', 'source': None}]


def test_examples_of_disabled_tasks_are_skipped(tools, vocabulary):
    messages = PromptBuilder(PROMPTS).plan_messages('...', tools[:1], vocabulary)
    assert 'BringObject' not in json.dumps(messages)
    assert 'FindObject' not in json.dumps(messages)  # not in the tools of the test


def test_schema_asks_for_every_argument(tools):
    items = plan_schema(tools)['properties']['plan']['items']['anyOf']
    unsupported, _, goto, bring = items
    assert unsupported['properties']['task'] == {'const': 'Unsupported'}
    assert goto['required'] == ['task', 'location']
    assert bring['required'] == ['task', 'object', 'destination', 'source']
    assert {'type': 'null'} in bring['properties']['source']['anyOf']
    assert 'anyOf' not in bring['properties']['destination']


@pytest.mark.parametrize(('said', 'person'), [
    ('Alex', 'Alex'), ('the person who is waving', 'waving'),
    ('person wearing a red shirt', 'wearing_red'), ('raising their left arm',
                                                    'raising_the_left_arm')])
def test_a_person_is_a_name_or_a_description(planner, llm, tool, tools, vocabulary, said, person):
    guide = tool('GuidePerson', required=['destination'], optional=['person'])
    llm.will_plan({'task': 'GuidePerson', 'destination': 'desk', 'person': said})
    result = planner.plan('...', [*tools, guide], vocabulary)
    assert args_of(result.plan[0]) == {'destination': 'desk', 'person': person}


@pytest.mark.parametrize('said', [None, 'a person', 'me', 'somebody'])
def test_anybody_is_no_argument(planner, llm, tool, tools, vocabulary, said):
    guide = tool('GuidePerson', required=['destination'], optional=['person'])
    llm.will_plan({'task': 'GuidePerson', 'destination': 'desk', 'person': said})
    result = planner.plan('...', [*tools, guide], vocabulary)
    assert args_of(result.plan[0]) == {'destination': 'desk'}


def test_an_unknown_description_is_reported(planner, llm, tool, tools, vocabulary):
    guide = tool('GuidePerson', required=['destination'], optional=['person'])
    llm.will_plan({'task': 'GuidePerson', 'destination': 'desk',
                   'person': 'wearing a brown jacket'})  # not 'wearing a green jacket'
    result = planner.plan('...', [*tools, guide], vocabulary)
    assert result.code == Interpret.Result.UNKNOWN_ENTITY
    assert result.explanation == 'wearing a brown jacket'


def test_a_text_keeps_its_words(planner, llm, tool, tools, vocabulary):
    tell = tool('Tell', required=['question'])
    llm.will_plan({'task': 'Tell', 'question': 'What is the time?'})
    result = planner.plan('...', [*tools, tell], vocabulary)
    assert args_of(result.plan[0]) == {'question': 'what is the time'}
