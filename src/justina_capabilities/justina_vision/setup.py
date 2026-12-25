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

PACKAGE_NAME = 'justina_vision'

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
    description='Skill level: DetectObjects, PerceivePeople, PerceivePlacement and PerceiveCloth',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': ['perception_skills = justina_vision.main:main'],
        # DetectObjects picks its detector by the 'backend' parameter.
        'justina_vision.detectors': ['onnx = justina_vision.detector:OnnxDetector'],
        # And PerceivePeople its pose estimator.
        'justina_vision.pose_estimators': [
            'onnx = justina_vision.pose_estimator:OnnxPoseEstimator'],
        # And its face recognizer, by 'face_backend'.
        'justina_vision.face_recognizers': [
            'opencv = justina_vision.face_recognizer:OpenCvFaceRecognizer'],
    },
)
