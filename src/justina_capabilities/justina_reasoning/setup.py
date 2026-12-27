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

PACKAGE_NAME = 'justina_reasoning'

setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        ('share/' + PACKAGE_NAME + '/config', glob('config/*.yaml')),
        ('share/' + PACKAGE_NAME + '/launch', glob('launch/*.launch.py')),
        ('share/' + PACKAGE_NAME + '/prompts', glob('prompts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fidel Martinez',
    maintainer_email='jorge.martinezram@ingenieria.unam.edu',
    description='Skill level: Interpret and AskImage served by the local language model',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': ['reasoning = justina_reasoning.main:main'],
        # llm_server picks its language model runtime by the 'backend' parameter.
        'justina_reasoning.llm_backends': [
            'llama_cpp = justina_reasoning.llm_backend:LlamaCppBackend',
        ],
    },
)
