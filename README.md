# justina_ws

ROS 2 Lyrical workspace for Justina, the service robot of the Biorobotics
Laboratory (FI UNAM) for RoboCup@Home.

## Layout

The software has three levels. Planning decides which Tasks run, a Task is a
behavior tree that combines Skills, and a Skill is a lifecycle node that
serves one or more Actions. Only the boundary between Task and Skill is ROS 2;
Planning and Task share one process.

```
src/
  justina_interfaces/          Actions, messages and services of every level
  justina_behavior/
    justina_executive/         Planning: missions, plan compiler, SkillRegistry
    justina_bt_nodes/          Task: BehaviorTree.CPP plugins
  justina_capabilities/        Skills
    justina_skill_utils/       pieces shared by the Skill servers (Python)
    justina_hri/               Listen, Say, DetectSound (Python)
    justina_reasoning/         Interpret, AskImage (Python)
    justina_vision/            DetectObjects, PerceivePeople, PerceivePlacement,
                               PerceiveCloth (Python)
    justina_navigation/        NavigateTo, FollowPerson, Nav2 configuration (C++)
    justina_manipulation/      pick, place, handover and the rest (C++)
    justina_gaze/              Gaze (C++)
    justina_perception/        point cloud pipeline and body filter (C++)
  justina_knowledge/           knowledge base: places, objects, people (C++)
  justina_robot/               description, controllers, bringup
  justina_simulation/          Gazebo worlds and simulation
```

The packages under `justina_behavior`, `justina_capabilities` and
`justina_knowledge` are empty for now; each one gets its code in its own step.

## Build and test with Docker

```bash
docker compose build
docker compose run --rm dev
# inside the container
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test && colcon test-result --verbose
```

The image installs the dependencies of every `package.xml` with rosdep; the
repository is mounted at `/justina_ws`. Rebuild the image after changing a
`package.xml`.

## Continuous integration

`.github/workflows/ci.yml` runs the same build and tests on every pull request
and on `main`, inside the `ros:lyrical-ros-base` image.
