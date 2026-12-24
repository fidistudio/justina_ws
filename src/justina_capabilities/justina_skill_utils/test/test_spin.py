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

"""spin_skills outlives the subscriptions that lifecycle transitions destroy."""

from justina_skill_utils import spin, spin_skills
from rclpy.exceptions import InvalidHandle


class FlakyExecutor:
    """Trips once over a destroyed subscription, then runs until shutdown."""

    def __init__(self):
        self.nodes = []
        self.spins = 0

    def add_node(self, node):
        self.nodes.append(node)

    def spin(self):
        self.spins += 1
        if self.spins == 1:
            raise InvalidHandle('cannot use Destroyable because destruction was requested')


def test_goes_on_after_an_invalid_handle(monkeypatch):
    executor = FlakyExecutor()
    monkeypatch.setattr(spin, 'MultiThreadedExecutor', lambda: executor)
    spin_skills(['camera', 'skill'])
    assert executor.nodes == ['camera', 'skill']
    assert executor.spins == 2
