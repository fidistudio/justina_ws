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

"""What a process takes from the GPU, for the tools that measure Skills."""

import subprocess


def used_vram(pid: int) -> str:
    """Ask nvidia-smi for the memory of a process, or of the whole GPU if it does not see it."""
    def query(what: str) -> list[str]:
        return subprocess.run(['nvidia-smi', f'--query-{what}', '--format=csv,noheader'],
                              capture_output=True, text=True, check=True).stdout.splitlines()
    try:
        for line in query('compute-apps=pid,used_memory'):
            if line.split(',')[0] == str(pid):
                return line.split(',')[1].strip()
        return f"{query('gpu=memory.used')[0]} in the whole GPU (other programs included)"
    except (OSError, subprocess.CalledProcessError, IndexError):
        return 'unknown, there is no nvidia-smi'
