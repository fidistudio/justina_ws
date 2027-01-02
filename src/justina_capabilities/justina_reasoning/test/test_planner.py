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

from diagnostic_msgs.msg import KeyValue
from justina_interfaces.action import Interpret
from justina_interfaces.msg import PlannedTask
from justina_reasoning.planner import Planner
from justina_reasoning.prompt_builder import amend_schema, plan_schema, PromptBuilder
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


@pytest.mark.parametrize(('step', 'expected'), [
    ({'comparison': 'largest', 'object': 'the drinks'},
     {'comparison': 'biggest', 'object': 'drinks'}),
    ({'comparison': 'heaviest', 'object': 'object'}, {'comparison': 'heaviest'})])
def test_objects_are_compared_with_fixed_words(planner, llm, tool, vocabulary, step, expected):
    compare = tool('CompareObjects', required=['comparison'], optional=['object'])
    llm.will_plan({'task': 'CompareObjects', **step})
    assert args_of(planner.plan('...', [compare], vocabulary).plan[0]) == expected


def test_an_unknown_comparison_is_reported(planner, llm, tool, vocabulary):
    compare = tool('CompareObjects', required=['comparison'], optional=['object'])
    llm.will_plan({'task': 'CompareObjects', 'comparison': 'tastiest', 'object': None})
    result = planner.plan('...', [compare], vocabulary)
    assert result.code == Interpret.Result.UNKNOWN_ENTITY
    assert result.explanation == 'tastiest'


def test_a_text_keeps_its_words(planner, llm, tool, tools, vocabulary):
    tell = tool('Tell', required=['question'])
    llm.will_plan({'task': 'Tell', 'question': 'What is the time?'})
    result = planner.plan('...', [*tools, tell], vocabulary)
    assert args_of(result.plan[0]) == {'question': 'what is the time'}


@pytest.fixture
def bring():
    """She is taking a drink to the white table; nobody said from where."""
    return [PlannedTask(task='BringObject', args=[
        KeyValue(key='object', value='drinks'), KeyValue(key='destination', value='white_table')])]


def test_a_change_has_ids_and_the_prompt_has_names(planner, llm, tools, vocabulary, bring):
    llm.answer = json.dumps({'change': 'destination', 'from': 'white table', 'to': 'refrigerator'})
    result = planner.amend('to the refrigerator instead', bring, tools, vocabulary)
    assert result.code == Interpret.Result.OK
    assert result.amend_mode == Interpret.Result.AMEND_PATCH
    assert result.patch.parameter == 'destination'
    assert (result.patch.old_value, result.patch.new_value) == ('white_table', 'fridge')
    messages, _schema = llm.requests[0]
    assert '"destination": "white table", "source": null' in messages[-1]['content']
    assert messages[-1]['content'].endswith('Person: to the refrigerator instead')


def test_a_change_may_say_what_the_order_did_not(planner, llm, tools, vocabulary, bring):
    llm.answer = json.dumps({'change': 'source', 'from': None, 'to': 'fridge'})
    patch = planner.amend('from the fridge', bring, tools, vocabulary).patch
    assert (patch.parameter, patch.old_value, patch.new_value) == ('source', '', 'fridge')


@pytest.mark.parametrize('answer, code, explanation', [
    ({'change': 'object', 'from': 'drinks', 'to': 'the banana'}, 'UNKNOWN_ENTITY', 'banana'),
    ({'change': 'object', 'from': 'drinks', 'to': 'null'}, 'PARSE_ERROR', ''),
    ({'change': 'object', 'from': 'drinks', 'to': 'the drinks'}, 'FINISHED', ''),
    ({'change': 'Finish'}, 'FINISHED', ''),
    ({'change': 'Unsupported', 'reason': 'dance'}, 'UNSUPPORTED', 'dance')])
def test_no_change(planner, llm, tools, vocabulary, bring, answer, code, explanation):
    llm.answer = json.dumps(answer)
    result = planner.amend('...', bring, tools, vocabulary)
    assert result.code == getattr(Interpret.Result, code)
    assert result.explanation == explanation
    assert not result.patch.parameter


def test_only_what_the_plan_has_can_change():
    schema = amend_schema({0: [
        {'task': 'GoTo', 'location': 'desk'},
        {'task': 'BringObject', 'object': 'coke', 'source': None, 'destination': 'desk'},
        {'task': 'GoTo', 'location': 'desk'}]})
    changes = [option['properties'] for option in schema['anyOf']]
    assert [(change['change']['const'], change['from']['const'])
            for change in changes if 'from' in change] == [
        ('destination', 'desk'), ('location', 'desk'), ('object', 'coke'), ('source', None)]
    assert {'Finish', 'Unsupported'} <= {change['change']['const'] for change in changes}


def test_with_several_orders_it_says_which(planner, llm, tools, vocabulary, bring):
    water = PlannedTask(task='BringObject', command_id=2, args=[
        KeyValue(key='object', value='water'), KeyValue(key='destination', value='white_table')])
    bring[0].command_id = 1
    change = {'change': 'destination', 'from': 'white table', 'to': 'fridge'}

    llm.answer = json.dumps({'order': 2, **change})
    result = planner.amend('the water to the fridge', [*bring, water], tools, vocabulary)
    assert result.patch.command_id == 2
    messages, schema = llm.requests[0]
    assert 'Order 1: [{' in messages[-1]['content']
    assert 'Order 2: [{' in messages[-1]['content']
    which = {(option['properties']['change']['const'], option['properties']['from']['const']):
             option['properties']['order']['enum']
             for option in schema['anyOf'] if 'from' in option['properties']}
    assert which['object', 'water'] == [2]
    assert which['destination', 'white table'] == [1, 2, None]

    llm.answer = json.dumps({'order': None, **change})
    result = planner.amend('to the fridge', [*bring, water], tools, vocabulary)
    assert result.patch.command_id == 0


@pytest.mark.parametrize('said', ['the person at the fridge', 'at the fridge'])
def test_a_person_at_the_place_of_the_step_is_anybody(planner, llm, tool, tools, vocabulary, said):
    find = tool('FindPerson', optional=['person', 'location'])
    llm.will_plan({'task': 'FindPerson', 'person': said, 'location': 'the fridge'})
    result = planner.plan('...', [*tools, find], vocabulary)
    assert args_of(result.plan[0]) == {'location': 'fridge'}
