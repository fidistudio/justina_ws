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

"""LlamaCppBackend with a small program in the place of llama-server."""

import os
from pathlib import Path
import signal
import stat
import sys
import time

from justina_reasoning.llm_backend import LlamaCppBackend, LlmError
import pytest

FAKE_SERVER = f"""#!{sys.executable}
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import sys

args = sys.argv[1:]
print('starting', args, flush=True)
if 'broken' in args[args.index('--model') + 1]:
    sys.exit('not a model')


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.reply(200, {{'status': 'ok'}})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        text = body['messages'][-1]['content']
        if text == 'fail':
            self.reply(400, {{'error': 'bad request'}})
            return
        self.reply(200, {{'choices': [{{'message': {{'content': text.upper()}}}}],
                          'timings': {{'prompt_n': 7}}, 'usage': {{'completion_tokens': 3}}}})

    def reply(self, code, body):
        self.send_response(code)
        self.end_headers()
        self.wfile.write(json.dumps(body).encode())


HTTPServer(('127.0.0.1', int(args[args.index('--port') + 1])), Handler).serve_forever()
"""


@pytest.fixture
def params(tmp_path):
    server = tmp_path / 'llama-server'
    server.write_text(FAKE_SERVER)
    server.chmod(server.stat().st_mode | stat.S_IXUSR)
    model = tmp_path / 'model.gguf'
    model.touch()
    vision_model = tmp_path / 'vision.gguf'
    vision_model.touch()
    return {'server_path': str(server), 'model_path': str(model),
            'vision_model_path': str(vision_model), 'context_tokens': 4096,
            'gpu_layers': 'all', 'load_timeout_s': 20.0, 'request_timeout_s': 5.0,
            'log_file': tmp_path / 'server.log'}


@pytest.fixture
def backend(params):
    backend = LlamaCppBackend()
    backend.load(params)
    yield backend
    backend.unload()


def ask(backend, text):
    return backend.generate([{'role': 'user', 'content': text}], {}, 10)


def is_running(pid):
    return Path(f'/proc/{pid}').exists()


def test_generate(backend):
    generation = ask(backend, 'hello')
    assert generation.text == 'HELLO'
    assert (generation.prompt_tokens, generation.tokens) == (7, 3)
    assert backend.description == 'model with llama.cpp'


def test_unload_ends_the_server(backend):
    pid = backend.pid
    assert is_running(pid)
    backend.unload()
    assert not is_running(pid)
    with pytest.raises(LlmError):
        ask(backend, 'hello')


def test_a_dead_server_starts_again(backend):
    dead = backend.pid
    os.kill(dead, signal.SIGKILL)
    while backend._process.poll() is None:
        time.sleep(0.01)
    assert ask(backend, 'hello').text == 'HELLO'
    assert backend.pid != dead


def test_errors_of_the_server(backend):
    with pytest.raises(LlmError, match='400.*bad request'):
        ask(backend, 'fail')


def test_load_says_why_it_failed(params, tmp_path):
    broken = tmp_path / 'broken.gguf'
    broken.touch()
    with pytest.raises(LlmError, match='not a model'):
        LlamaCppBackend().load({**params, 'model_path': str(broken)})
    with pytest.raises(FileNotFoundError):
        LlamaCppBackend().load({**params, 'model_path': str(tmp_path / 'missing.gguf')})
    with pytest.raises(FileNotFoundError):
        LlamaCppBackend().load({**params, 'vision_model_path': str(tmp_path / 'missing.gguf')})
