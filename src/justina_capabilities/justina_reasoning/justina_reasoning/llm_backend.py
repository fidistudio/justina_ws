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

"""Language model backends: the Strategy that llm_server picks by parameter."""

import base64
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import json
from pathlib import Path
import socket
import subprocess
import time
from typing import Any, Protocol
import urllib.error
import urllib.request

# {'role': 'system', 'user' or 'assistant', 'content': a text, or a list with image_part}
Message = Mapping[str, Any]

_HOST = '127.0.0.1'
_POLL_S = 0.1
_STOP_TIMEOUT_S = 5.0
_LOG_TAIL_CHARS = 600
_IMAGE_TOKENS = 512  # a larger image than about 720x720 is shrunk; more tokens take more VRAM


class LlmError(RuntimeError):
    """The model did not answer."""


@dataclass(frozen=True, slots=True)
class Generation:
    """What the model wrote and what it took."""

    text: str
    prompt_tokens: int  # read now; the ones cached from the last prompt are not here
    tokens: int
    seconds: float


def image_part(jpeg: bytes) -> dict[str, Any]:
    """Return an image as a part of the content of a message."""
    url = f'data:image/jpeg;base64,{base64.b64encode(jpeg).decode()}'
    return {'type': 'image_url', 'image_url': {'url': url}}


class LlmBackend(Protocol):
    """What llm_server needs from a language model."""

    description: str  # for the log: which model

    def load(self, params: Mapping[str, Any]) -> None:
        """Load and warm up the model; raise if it cannot run."""

    def generate(self, messages: Sequence[Message], schema: Mapping[str, Any],
                 max_tokens: int) -> Generation:
        """Answer the last message with JSON that follows the schema, or raise LlmError."""

    def unload(self) -> None:
        """Free the model and its memory."""


class LlamaCppBackend:
    """
    A llama.cpp server that runs as a child process.

    The model lives in the child, so ending it gives back all the VRAM, even
    the CUDA context that a library would keep in this process until it dies.
    The server also keeps the last prompt: when only the order changes, it
    does not read the instructions and the examples again.
    """

    def __init__(self) -> None:
        self.description = 'not loaded'
        self._params: Mapping[str, Any] = {}
        self._process: subprocess.Popen | None = None
        self._url = ''

    @property
    def pid(self) -> int | None:
        return self._process.pid if self._process is not None else None

    def load(self, params: Mapping[str, Any]) -> None:
        model = Path(params['model_path'])
        for path in (model, Path(params['vision_model_path'])):
            if not path.is_file():
                raise FileNotFoundError(f'no model at {path}')
        self._params = params
        self._start()
        self.description = f'{model.stem} with llama.cpp'

    def generate(self, messages: Sequence[Message], schema: Mapping[str, Any],
                 max_tokens: int) -> Generation:
        if self._process is None:
            raise LlmError('the model is not loaded')
        if self._process.poll() is not None:  # it died since the last answer
            self._start()
        start = time.monotonic()
        answer = self._post({
            'messages': list(messages),
            'max_tokens': max_tokens,
            'temperature': 0,
            'response_format': {'type': 'json_schema',
                                'json_schema': {'name': 'answer', 'schema': schema}},
        })
        return Generation(text=answer['choices'][0]['message']['content'],
                          prompt_tokens=answer['timings']['prompt_n'],
                          tokens=answer['usage']['completion_tokens'],
                          seconds=time.monotonic() - start)

    def unload(self) -> None:
        process, self._process = self._process, None
        if process is not None:
            process.terminate()
            try:
                process.wait(_STOP_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        self.description = 'not loaded'

    def _start(self) -> None:
        with socket.create_server((_HOST, 0)) as probe:
            port = probe.getsockname()[1]
        self._url = f'http://{_HOST}:{port}'
        log = Path(self._params['log_file'])
        with log.open('wb') as output:
            self._process = subprocess.Popen(
                [
                    # The kernel ends the server if this process dies without unload().
                    'setpriv', '--pdeathsig', 'TERM', '--',
                    self._params['server_path'],
                    '--model', self._params['model_path'],
                    '--mmproj', self._params['vision_model_path'],
                    '--image-max-tokens', str(_IMAGE_TOKENS),
                    '--host', _HOST, '--port', str(port),
                    '--ctx-size', str(self._params['context_tokens']),
                    '--gpu-layers', self._params['gpu_layers'],
                    '--fit', 'off',  # use what was asked, or fail: the VRAM budget counts on it
                    '--parallel', '1',
                    '--cache-ram', '0',  # one conversation: no copies of old prompts in RAM
                    '--reasoning', 'off',  # answer at once, without thinking first
                    '--offline',
                ],
                stdout=output, stderr=subprocess.STDOUT)
        try:
            self._wait_until_ready()
            self._post({'messages': [{'role': 'user', 'content': 'Hello.'}], 'max_tokens': 1})
        except LlmError as error:
            self.unload()
            tail = log.read_text(errors='replace')[-_LOG_TAIL_CHARS:]
            raise LlmError(f'{error}; the end of {log}:\n{tail}') from error

    def _wait_until_ready(self) -> None:
        deadline = time.monotonic() + self._params['load_timeout_s']
        while time.monotonic() < deadline:
            if self._process.poll() is not None:
                raise LlmError(f'llama-server ended with code {self._process.returncode}')
            try:
                with urllib.request.urlopen(f'{self._url}/health', timeout=1.0):
                    return
            except OSError:  # not listening yet, or 503 while it loads the model
                time.sleep(_POLL_S)
        raise LlmError('llama-server took too long to load the model')

    def _post(self, body: Mapping[str, Any]) -> dict[str, Any]:
        request = urllib.request.Request(
            f'{self._url}/v1/chat/completions', json.dumps(body).encode(),
            {'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(
                    request, timeout=self._params['request_timeout_s']) as response:
                return json.load(response)
        except urllib.error.HTTPError as error:
            reason = error.read().decode(errors='replace')[:_LOG_TAIL_CHARS]
            raise LlmError(f'llama-server answered {error.code}: {reason}') from error
        except (OSError, ValueError) as error:  # timeout, killed, or half an answer
            raise LlmError(f'llama-server did not answer: {error!r}') from error
