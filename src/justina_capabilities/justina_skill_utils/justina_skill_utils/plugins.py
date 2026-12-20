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


"""Load a model backend chosen by a ROS parameter, the Python way."""

from importlib.metadata import entry_points
from typing import Any


class PluginError(LookupError):
    """No plugin with that name is installed in the group."""


def load_plugin(group: str, name: str) -> Any:
    """
    Return the object that the entry point ``name`` of ``group`` points to.

    A package offers a backend by declaring it in its setup.py, for example
    ``entry_points={'justina_hri.tts_backends': ['piper = pkg.mod:PiperBackend']}``.
    """
    found = entry_points(group=group)
    if name not in found.names:
        available = ', '.join(sorted(found.names)) or 'none'
        raise PluginError(f'no plugin {name!r} in {group!r} (installed: {available})')
    return found[name].load()
