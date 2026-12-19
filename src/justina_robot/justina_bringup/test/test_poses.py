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

import subprocess
from pathlib import Path
from xml.etree import ElementTree

import pytest
import yaml

ROBOT_DIR = Path(__file__).resolve().parents[2]

POSES = yaml.safe_load((ROBOT_DIR / "justina_bringup/config/poses.yaml").read_text())

CONTROLLERS = yaml.safe_load(
    (ROBOT_DIR / "justina_controller_configuration/config/controllers.yaml").read_text()
)


def joint_limits() -> dict[str, tuple[float, float]]:
    model = ROBOT_DIR / "justina_description/robots/justina.urdf.xacro"

    urdf = subprocess.run(
        ["xacro", str(model)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout

    limits: dict[str, tuple[float, float]] = {}

    for joint in ElementTree.fromstring(urdf).findall("joint"):
        if joint.get("type") not in ("revolute", "prismatic"):
            continue

        name = joint.get("name")
        limit = joint.find("limit")

        assert name is not None, "Joint without name in URDF"
        assert limit is not None, f"{name} has no limit element"

        lower = limit.get("lower")
        upper = limit.get("upper")

        assert lower is not None, f"{name} has no lower limit"
        assert upper is not None, f"{name} has no upper limit"

        limits[name] = (float(lower), float(upper))

    return limits


@pytest.mark.parametrize("pose", sorted(POSES))
def test_pose_is_valid(pose: str) -> None:
    limits = joint_limits()

    for controller, targets in POSES[pose].items():
        owned = CONTROLLERS[controller]["ros__parameters"]["joints"]

        assert sorted(targets) == sorted(owned), (
            f"{controller} must list all its joints"
        )

        for joint, value in targets.items():
            assert joint in limits, f"{joint} does not exist in the URDF"

            lower, upper = limits[joint]

            assert lower <= value <= upper, (
                f"{joint}={value} outside [{lower}, {upper}]"
            )
