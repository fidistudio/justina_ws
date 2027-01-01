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

from glob import glob

from setuptools import find_packages, setup

PACKAGE_NAME = 'justina_hri'

setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        ('share/' + PACKAGE_NAME + '/config', glob('config/*.yaml')),
        ('share/' + PACKAGE_NAME + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fidel Martinez',
    maintainer_email='jorge.martinezram@ingenieria.unam.edu',
    description=(
        'Skill level: Listen, Say, DetectSound and DetectCall; the only owner of microphone'
        ' and speaker'
    ),
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': ['hri = justina_hri.main:main'],
        # Say picks its speech synthesizer by the 'backend' parameter.
        'justina_hri.tts_backends': [
            'piper = justina_hri.tts:PiperBackend',
            'silent = justina_hri.tts:SilentBackend',
        ],
        # Listen picks its speech recognizer the same way.
        'justina_hri.asr_backends': [
            'faster_whisper = justina_hri.asr:FasterWhisperBackend',
        ],
    },
)
