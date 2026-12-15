import subprocess
from pathlib import Path
from xml.etree import ElementTree

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
MESH_PREFIX = "package://justina_description/"


def expand_model(hardware: str = "gazebo") -> str:
    model = PACKAGE_DIR / "robots" / "justina.urdf.xacro"
    return subprocess.run(
        ["xacro", str(model), f"hardware:={hardware}"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout


def test_model_is_a_valid_urdf(tmp_path: Path) -> None:
    urdf = tmp_path / "justina.urdf"
    urdf.write_text(expand_model())
    subprocess.run(["check_urdf", str(urdf)], check=True)


def test_every_mesh_exists() -> None:
    meshes = ElementTree.fromstring(expand_model()).iter("mesh")

    missing = sorted(
        {
            filename
            for mesh in meshes
            if (filename := mesh.get("filename")) is not None
            and filename.startswith(MESH_PREFIX)
            and not (PACKAGE_DIR / filename.removeprefix(MESH_PREFIX)).is_file()
        }
    )

    assert not missing, f"Missing meshes: {missing}"


@pytest.mark.parametrize("hardware", ["gazebo", "mock"])
def test_ros2_control_covers_every_movable_joint(
    hardware: str,
) -> None:
    robot = ElementTree.fromstring(expand_model(hardware))

    movable = {
        name
        for joint in robot.findall("joint")
        if joint.get("type") != "fixed" and (name := joint.get("name")) is not None
    }

    controlled = [
        name
        for joint in robot.findall("ros2_control/joint")
        if (name := joint.get("name")) is not None
    ]

    assert sorted(controlled) == sorted(movable)


def test_each_gripper_has_a_single_actuator() -> None:
    robot = ElementTree.fromstring(expand_model())

    commanded = [
        name
        for joint in robot.findall("ros2_control/joint")
        if (name := joint.get("name")) is not None
        and joint.find("command_interface") is not None
        and name.startswith("gripper_")
    ]

    assert sorted(commanded) == [
        "gripper_left_left_finger_joint",
        "gripper_right_left_finger_joint",
    ]
