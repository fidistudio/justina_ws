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

"""From a question, maybe about an image, to the sentences to say. No ROS here."""

from collections.abc import Sequence
from datetime import datetime, timedelta
import json
from pathlib import Path

from justina_reasoning.llm_backend import Generation, image_part, LlmBackend, LlmError, Message

_MAX_TOKENS = 120  # two sentences
_SCHEMA = {'type': 'object', 'properties': {'answer': {'type': 'string', 'minLength': 1}},
           'required': ['answer'], 'additionalProperties': False}
_DAY = '%A, %B %-d, %Y'


class Answerer:
    """Asks the model, with the date and the time, which it cannot know."""

    def __init__(self, backend: LlmBackend, prompts_dir: Path) -> None:
        self._backend = backend
        self._system = (prompts_dir / 'answer_system.md').read_text()
        self._image_system = (prompts_dir / 'image_system.md').read_text()
        self.last_generation: Generation | None = None  # for the log

    def answer(self, question: str, now: datetime) -> str:
        """Return the sentences to say; raise LlmError if the model does not answer."""
        system = self._system.format(
            today=now.strftime(_DAY), tomorrow=(now + timedelta(days=1)).strftime(_DAY),
            time=now.strftime('%-I:%M %p'))
        return self._ask([{'role': 'system', 'content': system},
                          {'role': 'user', 'content': question}])

    def answer_about(self, jpeg: bytes, question: str) -> str:
        """Return what the model says of an image; raise LlmError if it does not answer."""
        return self._ask([
            {'role': 'system', 'content': self._image_system},
            {'role': 'user', 'content': [image_part(jpeg), {'type': 'text', 'text': question}]}])

    def _ask(self, messages: Sequence[Message]) -> str:
        self.last_generation = self._backend.generate(messages, _SCHEMA, _MAX_TOKENS)
        try:
            return json.loads(self.last_generation.text)['answer']
        except (ValueError, KeyError) as error:  # cut before the end
            raise LlmError(f'not an answer: {self.last_generation.text!r}') from error
