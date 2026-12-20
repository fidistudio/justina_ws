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


from importlib.metadata import EntryPoint, EntryPoints
import json

from justina_skill_utils import plugins
import pytest


@pytest.fixture
def fake_group(monkeypatch):
    found = EntryPoints([EntryPoint(name='dumps', value='json:dumps', group='g')])
    monkeypatch.setattr(plugins, 'entry_points', lambda group: found)


def test_loads_the_named_plugin(fake_group):
    assert plugins.load_plugin('g', 'dumps') is json.dumps


def test_unknown_name_lists_what_is_installed(fake_group):
    with pytest.raises(plugins.PluginError, match='installed: dumps'):
        plugins.load_plugin('g', 'loads')
