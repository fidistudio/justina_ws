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


from pathlib import Path
import random

from justina_hri.phrase_bank import PhraseBank, PhraseError
import pytest

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'


def test_shipped_phrases_load_and_have_a_fallback():
    bank = PhraseBank.from_yaml(CONFIG_DIR / 'phrases_en.yaml')
    assert bank.render('fallback', {})


def test_render_fills_slots_of_some_variant():
    bank = PhraseBank({'plan.goto': ['Going to the {location}.', 'To the {location}!']})
    sentence = bank.render('plan.goto', {'location': 'kitchen'}, random.Random(1))
    assert sentence in {'Going to the kitchen.', 'To the kitchen!'}


def test_unknown_key_and_missing_slot_raise_key_error():
    bank = PhraseBank({'greet': ['Hello {name}.']})
    assert 'greet' in bank and 'bye' not in bank
    with pytest.raises(KeyError):
        bank.render('bye', {})
    with pytest.raises(KeyError):
        bank.render('greet', {})


@pytest.mark.parametrize('templates', [
    {},
    ['not', 'a', 'mapping'],
    {'greet': []},
    {'greet': 'Hello.'},
    {'greet': ['']},
    {'greet': [42]},
    {'greet': ['Hello {name.']},
    {'greet': ['Hello {}.']},
    {'greet': ['Hello {0}.']},
])
def test_malformed_templates_raise_phrase_error(templates):
    with pytest.raises(PhraseError):
        PhraseBank(templates)


def test_malformed_yaml_raises_phrase_error(tmp_path):
    path = tmp_path / 'broken.yaml'
    path.write_text('greet: [unclosed\n', encoding='utf-8')
    with pytest.raises(PhraseError):
        PhraseBank.from_yaml(path)
