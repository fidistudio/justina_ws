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
    justina_hri/               Listen, Say, DetectSound, DetectCall (Python)
    justina_reasoning/         Interpret, AskImage (Python)
    justina_vision/            DetectObjects, PerceivePeople, PerceivePlacement,
                               PerceiveCloth (Python)
    justina_navigation/        Nav2, mapping, stability_guard, FollowPerson (C++)
    justina_manipulation/      MoveToNamedPose, Pick, Place, Handover (C++)
    justina_gaze/              Gaze (C++)
    justina_perception/        point cloud pipeline and body filter (C++)
  justina_knowledge/           knowledge base: places, objects, people (C++)
  justina_robot/               description, controllers, bringup, driver of the base
  justina_simulation/          Gazebo worlds and simulation
```

Some packages under `justina_capabilities` are still empty: so far there are
`justina_navigation`, `justina_skill_utils`, `justina_gaze`, MoveToNamedPose in
`justina_manipulation`, the point cloud
filter of `justina_perception`, DetectObjects and PerceivePeople in
`justina_vision`, Say and Listen in `justina_hri`, Interpret and AskImage in
`justina_reasoning`, the arena layer of
`justina_knowledge` and a minimal executive (`justina_executive` and
`justina_bt_nodes`); each one gets its code in its own step.

## Manual

`docs/manual` has the manual for new members of the laboratory, in Spanish and in LaTeX: how the
architecture works, what each Skill does, how to add a Task or a Skill and where to change each
thing. To build `docs/manual/build/manual.pdf`:

```bash
sudo apt install latexmk texlive-luatex texlive-latex-extra texlive-pictures \
    texlive-lang-spanish tex-gyre fonts-dejavu
cd docs/manual && latexmk
```

## Hardware contract

Everything above the hardware layer talks to the robot through these topics
and frames, the same in Gazebo and on the real Robotino:

| Interface | Topic | Type |
| --- | --- | --- |
| Velocity command | `/base/cmd_vel` | `geometry_msgs/TwistStamped` |
| Odometry, `odom -> base_footprint` | `/base/odom` | `nav_msgs/Odometry` |
| Laser, frame `laser_link`, +-90 degrees | `/base/scan` | `sensor_msgs/LaserScan` |
| Color of the head camera (`rgb8` or `bgr8`), frame `camera_color_optical_frame` | `/camera/color/image_raw` | `sensor_msgs/Image` |
| Its depth, aligned to the color, same frame | `/camera/depth/image_raw` | `sensor_msgs/Image` |
| Its calibration | `/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| Emergency stop (true = pressed) | `/base/emergency_stop` | `std_msgs/Bool` |

Only `twist_mux` (from `justina_bringup`) publishes `/base/cmd_vel`. Its
inputs are `/navigation/cmd_vel` (Nav2) and `/teleop/cmd_vel` (a person, who
wins); `/base/emergency_stop` blocks both. In Gazebo, `cmd_vel_watchdog` plays
the part of the Robotino driver: it stops the base in the same way when
commands stop arriving, with wider velocity limits. The head camera connects to the
main computer, not to the PC of the Robotino, so its images never cross the
network. To try the emergency stop:

```bash
ros2 topic pub --once /base/emergency_stop std_msgs/msg/Bool "{data: true}"
```

## The two computers

The real robot has two, joined by ethernet. The PC of the Robotino runs the
hardware layer in an image of its own, small and already compiled
(`docker/robotino`); the main computer runs everything else.

| Computer | Starts | What runs there |
| --- | --- | --- |
| Robotino | `robotino.launch.py`, the default command of its image | the base and its brake, the laser, the model and the controllers |
| Main | any launch file with `hardware:=real` | `twist_mux`, the head camera, Nav2, MoveIt and the Skills |

**Not finished:** there is no driver yet for the grippers: their joints are mock
ones, which move nothing. The other drivers have not been tried on the robot.

Build the image on any computer with the repository, and take it to the
Robotino over the ethernet:

```bash
docker build -f docker/robotino/Dockerfile -t justina-robotino:lyrical .
docker save justina-robotino:lyrical | gzip | ssh <user>@172.27.1.1 'gunzip | docker load'
```

Then, on the Robotino, with the container of the Jazzy image stopped (both
open the same serial ports) and the ethernet cable plugged in:

```bash
docker run --rm -it --name justina_robotino --network host --ipc host \
    --privileged -v /dev:/dev justina-robotino:lyrical
```

The cable may be unplugged later: the data comes back alone. But Fast DDS
does not listen on an interface that was down when it started, so if the
container started without network, start it again.

Both sides use `ROS_DOMAIN_ID` 42, not the 0 of the image of the laboratory,
and `docker/fastdds.xml`. Their clocks must agree (chrony), or TF and the
costmaps reject the data of the other computer.

### The base and its brake

`robotino_driver` (`justina_base`) obeys `/base/cmd_vel` and publishes
`/base/odom` and `/base/emergency_stop`. It repeats the velocity to the base
every 20 ms, and that velocity is zero:

- after 0.5 s without a command, for example when the ethernet is cut;
- while the stop button or the bumper is pressed;
- until the base tells how the stop button is.

After any of them the base waits for a new command. In Gazebo,
`cmd_vel_watchdog` brakes with the same code (`VelocityCommand`).

`justina_base/config/robotino_driver.yaml` has the address of the base, the
limits (0.5 m/s and 1.0 rad/s to begin with) and the stop button. **The first
time on the robot, with the wheels off the ground,** press the button and look
at `/base/emergency_stop`: if it is `true` when released, change
`stop_pressed_value`.

The library of Festo is only in the image of the Robotino. Elsewhere the
package builds and runs its tests without it, but not the executable.

### The arms, the head and the torso

`justina_dynamixel` is the ros2_control hardware of the Dynamixel MX motors.
There is one component for each serial port (`arm_right`, `arm_left` and
`head`), which runs in its own thread at 50 Hz:

- on activation the joints hold where they are, and nothing moves until a
  controller gets a goal;
- the motors never lose their torque, not even when the launch file ends: hold
  the arms before turning off their power;
- no joint turns faster than 0.6 rad/s. With `hardware:=real`, Gaze and
  Manipulation plan at 0.5 rad/s, and Gaze within the limits of the real head
  (`config/real_robot.yaml` of each one).

`justina_description/ros2_control/dynamixel_motors.yaml` has the id, the zero,
the direction, the limits and the sag of every motor, taken from the software of
the laboratory. **The first time on the robot,** turn the motors off and on,
start `robotino.launch.py joints:=passive`, which gives them no torque, move
each joint by hand and compare `/joint_states` with the angle that you see. The
controllers of those joints fail to start then, as they should.

`justina_torso` does the same with the torso and its Pololu Jrk, at 20 Hz. The
Jrk keeps the speed, the gains and the two ends of its travel in its own
configuration, which this software does not change.

If an arm, the head or the torso is missing at the start, the rest works
without it. If it stops answering later, its component goes to `unconfigured`,
and its controller and `joint_state_broadcaster` stop. Once it answers again,
on the Robotino:

```bash
docker exec -it justina_robotino /entrypoint.sh bash
ros2 run controller_manager hardware_spawner arm_right --activate
ros2 run controller_manager spawner joint_state_broadcaster arm_right_controller
```

### Without the robot

`docker/robotino/test_network.sh` runs the image of the Robotino in one
container and listens from another, with nothing between them but a virtual
ethernet; it also unplugs that ethernet and plugs it in again. CI runs it too.

To try the whole software that way, Gazebo plays the Robotino:

```bash
alias two='docker compose -f compose.yaml -f compose.two_computers.yaml'
two up -d robotino main
two exec robotino bash -ic 'ros2 launch justina_gazebo sim.launch.py initial_pose:=navigate'
# in another terminal
two exec main bash -ic 'ros2 launch justina_navigation navigation.launch.py hardware:=remote_gazebo'
two down   # at the end
```

`hardware:=remote_gazebo` starts no hardware layer and keeps the clock of
Gazebo. Here `twist_mux` runs next to Gazebo, not in the main computer.

## Mapping and navigation

On Setup Day the map is made once per venue, driving the robot by hand:

```bash
ros2 launch justina_navigation mapping.launch.py    # rviz:=false to skip RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
    -r cmd_vel:=/teleop/cmd_vel -p stamped:=true
ros2 run justina_navigation save_map <venue>
```

`save_map` writes `<venue>/map.yaml` (and the slam_toolbox state) under
`$JUSTINA_MAPS_DIR`, or `~/justina_maps` when it is unset; in the Docker
container that is `/justina_ws/maps`. The tests then load it with:

```bash
ros2 launch justina_navigation navigation.launch.py venue:=<venue>
```

Both launch files start Gazebo too (`hardware:=gazebo`, the default). With
`hardware:=real` they start no hardware layer, only the head camera and
`twist_mux`, and use the system clock; see [The two computers](#the-two-computers).

In Gazebo, Justina spawns at the pose that
`justina_gazebo/config/spawn.yaml` gives the world (`world:=`, by default
`biorobotics_lab`); `x:=`, `y:=` and `yaw:=` of `sim.launch.py` override it.

A map made with `mapping.launch.py` starts where the robot started, so the
default start pose of `navigation.launch.py` (`x`, `y`, `yaw` in the map, all 0)
is right for it. The saved map of `biorobotics_lab` is different: it has the axes
of the Gazebo world, and Justina starts at (-0.5, 0) facing -x. With this map,
give the start pose in RViz with **2D Pose Estimate** before sending a goal.

A new world gets its entry in `spawn.yaml`. The loose objects of a world, such
as the can on the white table of the lab, are in `config/objects.yaml`, by scene:
`scene:=pick_and_place` sets the tables and the cabinet of that test (`objects:=false` leaves
them out). To add an object of the [YCB set](https://www.ycbbenchmarks.com), see
`justina_gazebo_worlds/tools/import_ycb.py`.

To check that the costmaps loaded `nav2.yaml` (without it they run on Nav2's
defaults, a radius of 0.1 m and no laser):

```bash
ros2 param get /local_costmap/local_costmap robot_radius    # 0.27
ros2 param get /global_costmap/global_costmap robot_radius  # 0.27
```

### What the head camera adds

The laser sees only a plane 20 cm above the floor. `points_filter`
(`justina_perception`, started by `navigation.launch.py`) turns the depth image
of the head camera into `/perception/points_filtered`: one of every 4 pixels
per row and column, without the points of the robot itself. The body comes from
the collision meshes of the URDF, one box per link plus 5 cm. What the robot holds is
not an obstacle either: `/manipulation/status` tells its box, which also leaves the cloud
with 5 cm more, and only while the gripper holds it.

The `voxel_layer` of both costmaps marks what that cloud has between 8 cm and
1.6 m of height, such as table tops and low boxes. The floor is not marked, but
seeing it clears what is gone. What leaves the view of the camera stays marked
until the head looks there again, so drive with Gaze in `LOOK_ALONG_PATH`, as
the `Navigate` subtree does.

`collision_monitor` brakes with the laser and with the same cloud, between 10 cm
and 1.6 m. If either one stops for 1 s, the robot stops, and goes on when the data
returns. If the cloud does not return in 7 s (`cloud_timeout`), `camera_guard` says
so with Say and the robot goes on with the laser only, at 35 % of its speed
(`laser_only_percent`), until the cloud is back. `/navigation/laser_only` tells
which mode it is in. The laser has no such fallback.

To check the cloud and the costmap:

```bash
ros2 topic hz /perception/points_filtered
ros2 param get /local_costmap/local_costmap plugins   # must list voxel_layer
```

In RViz, add a PointCloud2 display of `/perception/points_filtered` (best
effort) to see it over the costmaps. The parameters are in
`justina_perception/config/perception.yaml` and `nav2.yaml`.

## Say and Listen

The Say Skill speaks with [Piper](https://github.com/OHF-Voice/piper1-gpl)
on the CPU. It is a lifecycle node, `/hri/say`, in the `hri` process, next to
Listen and the microphone node:

```bash
ros2 launch justina_hri hri.launch.py             # configures and activates Say and Listen
ros2 action send_goal /hri/say justina_interfaces/action/Say \
    "{template_key: plan.goto, slots: [{key: location, value: kitchen}]}"
ros2 action send_goal /hri/say justina_interfaces/action/Say "{text: 'Hello.'}"
ros2 topic echo /hri/said
```

In a tree, `Say` waits until she finishes the sentence. `Announce` has the same ports for what to
say but goes on as soon as the sentence is in the queue of Say, so she drives while she tells that
she took the coke. It is only for notices. Use `Say` for questions, for what she tells a person in
front of her, and to ask for help or warn of a movement. A question never talks over a notice: it
waits for its turn in the queue.

Phrases live in `justina_hri/config/phrases_en.yaml`, parameters in
`hri.yaml`. With `backend: silent` and `audio_device: null` it runs without
Piper or a sound card, which is how CI tests it.

The Docker image already has Piper and the default voice. Its sound goes to
the host's PulseAudio or PipeWire through the socket that `compose.yaml`
mounts; to check it, run `speaker-test -t wav -c 1 -l 1` in the container.

To run Say on a host without Docker, install Piper and the voice by hand
(Piper is only on PyPI, so rosdep cannot install it):

```bash
pip install --break-system-packages piper-tts==1.9.2   # or inside a venv
sudo mkdir -p /opt/justina/voices && sudo chown "$USER" /opt/justina/voices
python3 -m piper_tts.download_voices en_US-lessac-medium \
    --download-dir /opt/justina/voices
```

Listen turns one phrase into text and, when asked, into a place, a name or a
drink of the knowledge base. `/hri/audio_capture` publishes the microphone on
`/hri/audio` in 32 ms blocks; Listen cuts the phrase with Silero VAD, cleans
it with noisereduce and transcribes it with faster-whisper:

```bash
ros2 action send_goal --feedback /hri/listen justina_interfaces/action/Listen \
    "{mode: 1, vocabulary_kind: locations, timeout_s: 8.0}"   # 1 = CLOSED_SET
ros2 action send_goal /hri/listen justina_interfaces/action/Listen "{mode: 0}"   # free text
ros2 action send_goal /hri/listen justina_interfaces/action/Listen \
    "{mode: 0, vocabulary_kind: objects locations}"   # free text, with hints
ros2 topic echo /hri/listen/state
```

Whisper hears better the words that it expects, above all with an accent ("coke" easily
becomes "code"). So Listen gives it the names of `vocabulary_kind` and their aliases: in a
closed set, those of the possible answers, and in free text, those of the kinds that the goal
names. They are only hints: other words can still be heard.

With `device: auto` Listen runs Whisper `medium` on the GPU when CTranslate2
sees one, and `base.en` on the CPU otherwise; the log says which. For the GPU,
enter the container with the NVIDIA file:

```bash
docker compose -f compose.yaml -f compose.nvidia.yaml run --rm dev
```

The image already has faster-whisper, the CUDA libraries it loads and both
models in `/opt/justina/models/whisper`. Closed-set answers need the
knowledge base running, because the vocabulary comes from there. To run Listen
on a host without Docker:

```bash
pip install --break-system-packages faster-whisper==1.2.1
pip install --break-system-packages nvidia-cublas-cu12 "nvidia-cudnn-cu12==9.*"  # GPU only
```

and set `download_root` to a folder of yours: the models download there the
first time.

To choose the Whisper model with the voices of the team, record the 30 orders of
`justina_hri/tools/orders_to_record.yaml` (some 5 minutes for each person) and compare:

```bash
python3 src/justina_capabilities/justina_hri/tools/record_orders.py --speaker <name>
python3 src/justina_capabilities/justina_hri/tools/measure_listen.py --verbose
```

It says how many orders each model hears well, with and without hints and noise reduction, how
long it takes and its VRAM. It downloads the models that are missing (about 4 GB the first time) to
`models/whisper`. The recordings stay in `recordings/`, out of git. The model that Listen uses is
`model_gpu` in `hri.yaml`; the image has the ones of `WHISPER_MODELS` in `docker/Dockerfile`.

With the first voice of the team, on an RTX 5080, with hints and `denoise_strength: 0.7`:

| Model | Right, of 30 | Median time | VRAM |
| --- | --- | --- | --- |
| `small` | 24 | 0.04 s | 526 MiB |
| `medium` | 29 | 0.11 s | 1070 MiB |
| `large-v3-turbo` | 26 | 0.13 s | 1070 MiB |

### DetectSound

DetectSound waits for a known sound, a doorbell or a knock on the door, and answers as
soon as it hears it. It is the lifecycle node `/hri/detect_sound`: every 160 ms it asks
[YAMNet](https://www.kaggle.com/models/google/yamnet) (Apache-2.0), on the CPU, what
sounds are in the last second of `/hri/audio`. Download the model once, into the folder of
the others (see [DetectObjects](#detectobjects)):

```bash
cd models
yamnet=https://huggingface.co/zeropointnine/yamnet-onnx/resolve/ac2ca3bd45d12ec1f19f1144205ea529b4e9dedf
wget $yamnet/yamnet.onnx $yamnet/yamnet_class_map.csv
```

```bash
ros2 action send_goal /hri/detect_sound justina_interfaces/action/DetectSound \
    "{sound_class: doorbell, timeout_s: 30}"      # or knock
```

`code` is 0 `DETECTED`, 1 `TIMEOUT` or 2 `UNAVAILABLE`: a sound that it does not know. The
classes of YAMNet that count as each sound are in `hri.yaml`, with `min_score`. Measured with
503 recordings of [FSD50K](https://zenodo.org/records/4060432), and `min_score: 0.2`:

| Recordings | `doorbell` | `knock` |
| --- | --- | --- |
| 144 doorbells | 83 % (78 % if they are quieter) | 3 % |
| 70 knocks | 4 % | 70 % |
| 289 others, with music, dishes and bells | 9 % | 9 % |
| of them, the ones with voices | 3 % | 3 % |

It has not been measured with the microphone of the robot. On Setup Day, ring the
doorbell of the arena, if there is one: `score` says how sure it is.

## Interpret

Interpret turns what a person said into a plan: a list of Tasks with the ids
of the knowledge base. It is a lifecycle node, `/reasoning/llm_server`, that
runs Qwen3.5-4B in `llama-server` (llama.cpp), a child process: cleanup ends it
and gives back all its VRAM. The Docker image already has the program and the
model. [AskImage](#askimage) uses the same node and the same model.

What Justina can be asked to do is in the TaskCatalog,
`justina_executive/config/tasks.yaml`: each Task has a description, its
arguments and examples, and the prompt is made of them. To teach her a Task, add it
there; with `enabled: false` the model does not know that it exists. The rest of the prompt
is in `justina_reasoning/prompts`.

The model writes the names as it heard them, and `llm_server` looks for them in the
knowledge base. So an unknown place is an answer, `UNKNOWN_ENTITY` with the name in
`explanation`, and not a trip to some other place. What she cannot do is
`UNSUPPORTED`: giving an object to a person ("bring me...") is not supported yet. "Nothing,
thank you" is `FINISHED`.

A person is a name of the knowledge base or one of the `DESCRIPTIONS` of
`justina_reasoning/vocabulary.py`: what PerceivePeople can tell of somebody (a gesture, a
posture or the color of the shirt). Descriptions have to be the same, because a "brown jacket"
sounds too much like a "green jacket".

With the mode `ANSWER` it answers a question or tells something, in `answer`, ready for Say. The
prompt, `prompts/answer_system.md`, says who Justina and her team are, and gets the date and the
time of the computer: check both before a competition. The mode `AMEND` changes one argument of
the plan that she is doing (see Executive). If the plan has several orders, the patch says which one
changes, or 0 if the person did not, and `EXTRACT` does not work yet.

To try it by voice, without moving, run the `understand` mission (see Executive):
she asks for an order, says the plan and asks if it is right (`ConfirmPlan`). With a no, she
asks for the order again. The executive log has the plan too.

To know how many orders it gets right, how long it takes and its VRAM:

```bash
python3 src/justina_capabilities/justina_reasoning/tools/measure_interpret.py
```

With `--orders src/justina_capabilities/justina_reasoning/tools/changes_biorobotics_lab.yaml` it
measures 46 changes, 30 to one order and 16 to one of three, the mode `AMEND`. Without it, it reads the 86 orders of `tools/orders_biorobotics_lab.yaml` and needs neither Gazebo nor any
node. After changing the prompt, a Task or the model (`--model <file.gguf>`), run it
again. Before the lab had rooms, the model of 4B got 62 of 69 right. With 50 orders and fewer Tasks, on an RTX 5080 an order takes 0.26 s (0.5 s
at most) and the model 3100 MiB of VRAM. On a CPU an order takes many seconds.

On a host without Docker, build [llama.cpp](https://github.com/ggml-org/llama.cpp) v1.2.0
with `-DGGML_CUDA=ON`, download `Qwen3.5-4B-Q4_K_M.gguf` and `mmproj-F16.gguf` from
[unsloth/Qwen3.5-4B-GGUF](https://huggingface.co/unsloth/Qwen3.5-4B-GGUF), and set
`server_path`, `model_path` and `vision_model_path` in `justina_reasoning/config/reasoning.yaml`.

## AskImage

AskImage answers a question about an image in one phrase, ready for Say. The model of
Interpret can see too, with a second file (`vision_model_path`, 0.7 GB), so `/reasoning/llm_server`
serves both: one answer at a time, and an order may wait for an image.

In a tree, `PerceivePeople` in mode `photo` cuts a person out of the image and `AskImage` answers
about the photo. The `hri` mission asks how the first guest looks. What is the same for every
question is in `prompts/image_system.md`.

To try a question on some photos, with no node running, and to see the time and the VRAM:

```bash
python3 src/justina_capabilities/justina_reasoning/tools/ask_image.py photo.jpg --question "..."
```

Against the rules of color that the `hri` mission used before, in the same photos of 51 people of
COCO, with the answers checked by eye:

| | Shirt color right | Trousers color right |
| --- | --- | --- |
| Rules over the pixels | 32 of 48 | 39 of 49 |
| AskImage | 48 of 48 | 48 of 49 |

It also tells the hair and the hat, and the glasses of 3 of the 10 people who wear them. In Gazebo,
with a guest against the light, once it called a white shirt gray and black hair brown. An answer
takes 0.8 s on an RTX 5080, where the model and its eyes take 3856 MiB of VRAM, and some 9 s on a
CPU of 4 cores.

## Knowledge base

`justina_knowledge` is the single source of truth for rooms, places, objects
and names, and of the people it meets. It reads the arena of the venue,
`justina_knowledge/config/arenas/<venue>.yaml`, and serves:

```bash
ros2 launch justina_knowledge knowledge.launch.py   # venue:=biorobotics_lab
ros2 service call /knowledge/resolve justina_interfaces/srv/Resolve \
    "{kind: location, spoken: the refrigerator}"
ros2 service call /knowledge/get_vocabulary justina_interfaces/srv/GetVocabulary \
    "{kind: locations}"           # guests: person_names and guest_names
ros2 service call /knowledge/search_plan justina_interfaces/srv/SearchPlan \
    "{object_or_category: coke}"   # where to look for it, best place first
```

Places have aliases ("refrigerator" is the fridge) and one or more
navigation poses `[x, y, yaw]` in the map. The poses of `biorobotics_lab` were
picked on `maps/biorobotics_lab`; after a new map, check them in RViz and
edit the YAML. In a competition this file is rewritten in the Setup Days.

A room, such as the kitchen, has `search_poses`, where she stands to look at the whole room, and
each place says in which `room` it is. A room may be `part_of` another. The lab is a single open
room, so `biorobotics_lab.yaml` splits it into a kitchen, a living room, an office and a bedroom, as in
the arena of the competition, and its furniture plays the one of a home. "Go to the lab" takes her to the
search pose of the whole lab.

To take or leave objects on a piece of furniture it also needs a `surface`: a point
`[x, y, z]` on top of it, less than 35 cm from the edge and in front of the navigation pose
(Publish Point in RViz). The tables and the desks have one; the shelves and the fridge do not.
`usual_locations`, of a category or of one object, says where to look for it when nobody says
where it is.

`tidy_to`, of a category, says where it goes when she tidies up, and that is also how a category is
the trash: `tidy_to: trash_bin`. The bin is a place of `class: container`: its `surface` is the
middle of its mouth, she drops things into it and never looks for an object there. A cabinet has `shelves`, each one with its own `surface` and, to
reach it, its own `nav_poses`: those of the cabinet are to see all of it. If a
category goes to a cabinet, `/knowledge/get_destination` gives the shelf where most of its objects were seen
and, if there are none, the one with fewest objects. If that shelf is `within_reach: false`, it also gives
another one where to leave it. The arm reaches the ones between 0.6 and 0.9 m:

```bash
ros2 service call /knowledge/get_destination justina_interfaces/srv/GetDestination "{object: coke}"
```

A shelf is also a location (`/knowledge/update_object` takes it), but it is not in the vocabulary: an order
names the cabinet. The pantry and the trash bin of `biorobotics_lab.yaml` are only in Gazebo.

`size_cm` and `weight_g` of an object answer "what is the biggest drink on the desk" or "the
heaviest object" (`/knowledge/compare_objects`). She recognizes the objects of the table and compares these
numbers, not what the camera measures, which only sees the front. An object without them never
wins, so measure all of them in the Setup Days. Those of `biorobotics_lab.yaml` are approximate.

It remembers where each object was last seen. The Tasks tell it with
`/knowledge/update_object` when they see an object, take it or leave it, and
`/knowledge/search_plan` gives that place first and then the usual ones. It is a hint and
not a certainty, because somebody may move the objects: if the object is not there, she
forgets it and goes to the next place. There is one place per object, so two cokes count as
one, and the place is the one where she was looking: if two tables are close, the object
may be on the other one. To see what she remembers:

```bash
ros2 service call /knowledge/query_objects justina_interfaces/srv/QueryObjects "{}"
```

It is only in memory, and she forgets it each time the node becomes active. To do it before a
new test, `ros2 lifecycle set /knowledge deactivate` and then `activate`.

It also remembers the people that Justina meets: `/knowledge/remember_person` keeps a
name and a face (and the role, drink and description, if given), and
`/knowledge/match_person` tells whose face it is. They are only in memory, the faces
as numbers and never as photos. They are gone when the node stops, or before a new
test with:

```bash
ros2 service call /knowledge/forget_people std_srvs/srv/Trigger
```

With `publish_tf: true` (`justina_knowledge/config/knowledge.yaml`, on by
default) every place is also on `/tf_static`: `nav/<location>` is where the
robot stands to reach it and `room/<room>` where it looks around the room.
Add a TF display in RViz to see them on the map and check that the robot
really goes there.

## DetectObjects

DetectObjects finds the objects of the arena in the image of the head camera
and places them in the map with the depth. It is a lifecycle node,
`/perception/detect_objects`, in the `perception_skills` process. The process
receives the camera once, in `/perception/rgbd_source`, and only while a Skill
is active.

The detector is a [YOLOE](https://docs.ultralytics.com/models/yoloe/) model
with its classes fixed to the objects of the arena. Nothing is trained: each
class is a phrase, `detector_phrase` in the arena YAML, that says how the
object looks ("red soda can"). Export it once per list of objects, on any
computer with internet (outside Docker, about 6 GB for PyTorch):

```bash
python3 -m venv ~/yoloe
~/yoloe/bin/pip install ultralytics pyyaml onnx onnxslim \
    git+https://github.com/ultralytics/CLIP.git
~/yoloe/bin/python src/justina_capabilities/justina_vision/tools/export_detector.py \
    src/justina_knowledge/config/arenas/biorobotics_lab.yaml --output models/detector.onnx
```

Photos recognize better than phrases. Put about 8 of each object, taken with the
camera of the robot, in `models/photos/<object id>/` and add `--photos models/photos`.
It asks once for the box around the object in each photo; the objects without
photos keep their phrase. The manual (*Enseñarle con fotos*) says how to take them.

The weights it downloads (about 320 MB) stay in `models/` too, for the next time.

The robot reads `$JUSTINA_MODELS_DIR/detector.onnx`, or
`~/justina_models/detector.onnx` when it is unset; in the Docker container that
is `/justina_ws/models`. The models of Ultralytics are AGPL-3.0, so git ignores
that folder. In the Setup Days, write the official objects in the arena YAML
and export again. If the model and the arena do not match, DetectObjects says
which objects are missing in the log.

The `find_object` mission of the [executive](#executive) uses it. To try it alone,
with Gazebo, Gaze and the knowledge base running:

```bash
ros2 launch justina_vision vision.launch.py use_sim_time:=true   # map_frame:=odom without a map
ros2 action send_goal /perception/detect_objects justina_interfaces/action/DetectObjects \
    "{queries: [drinks], want_attributes: true}"                 # [] looks for everything
ros2 action send_goal --feedback /perception/detect_objects \
    justina_interfaces/action/DetectObjects "{queries: [coke], mode: 1}"   # 1 = WATCH
```

A query is an object id, a name, an alias or a category. `NOT_FOUND` comes after
looking at 3 images (`once_attempts`). Each detection has the center and size of
its box in the map. The box covers what the camera sees: looking well down
(about 45 degrees) it is the whole object, at eye level only its front.
Not done yet: `location_id` (it looks everywhere), `mask` and `resting_on`
(always empty); the only attribute is `color`.

The size leaves out the pixels where the depth jumps, because at the border of an
object the camera mixes its depth with that of the background. The jump that counts
is 2 cm, and it grows with the square of the distance, as the noise of the camera
does. The `color` is corrected with the average color of the image, so a yellow lamp
does not turn a white cup orange.

To see what it chose, `/perception/result_image/compressed`
(`sensor_msgs/CompressedImage`) has the whole image of the last answer: a gray
box, with name and confidence, for everything the detector saw and a thick green
one for the best object that was asked for. No green box means `NOT_FOUND`.
`navDebug.rviz` of `justina_navigation` shows it in the "Perception result" panel;
RViz needs the package `compressed_image_transport` for it, which rosdep installs.
There is one picture per finished goal (none in `WATCH`), some 25 kB, and the topic
is latched, so a screen that connects later gets the last one. The screen of the
Robotino will show this same topic, and the next vision Skills will publish in it.
For the "Communicating Perception" rule (rulebook 2027), the Task must also say
that the picture is on the screen and ask the referee to confirm it.

With `device: auto` it runs on the GPU when ONNX Runtime can use it, and on the
CPU otherwise (about 0.4 s per image); the log says which. The parameters are in
`justina_vision/config/vision.yaml`. The Docker image has ONNX Runtime. On a
host without Docker, `pip install --break-system-packages onnxruntime` is
enough for the CPU; for the GPU, uninstall that package and install
`"onnxruntime-gpu[cuda,cudnn]==1.26.0"` and `nvidia-cublas-cu12`.

ONNX Runtime 1.26 has no kernels built for the RTX 50 series, so on those GPUs
CUDA compiles them the first time the model loads (tens of seconds) and keeps
them. `compose.nvidia.yaml` puts that cache in `.cuda_cache/`, in the workspace,
so a new container finds it. It is compiled again with another GPU or another
version of ONNX Runtime: before a test, run `find_object` once on that computer.

## PerceivePeople

PerceivePeople tells who is in front of the robot, where, and what they are
doing. It is the lifecycle node `/perception/perceive_people`, in the same
process as DetectObjects. While it is active it publishes everybody it sees in
`/perception/people` (`PersonArray`, up to 15 Hz, the closest first), and Gaze
follows one of them with `TRACK_PERSON`. For each person:

- `track_id` stays the same while the robot turns the head and the person walks,
  because people are matched by their position in the map. Somebody who is not
  seen for 3 s (`forget_s`) gets a new one.
- `pose` is the center of the torso, `head` is where to look, and `keypoints` are
  the 17 of COCO; the ones it cannot see have score 0.
- `posture` and `gesture` come from rules over the keypoints
  (`gesture_rules.py`). With the legs or the hips out of the image the posture is
  often unknown. A hand waves when it swings over the shoulder without coming
  down; that needs several images per second, so on the CPU it may look like a
  raised arm.

It uses three models, the same ones for every venue: a
[YOLO26 pose](https://docs.ultralytics.com/tasks/pose/) model and, for the faces,
YuNet (MIT) and SFace (Apache-2.0) of the
[OpenCV Zoo](https://github.com/opencv/opencv_zoo). Without any of them it does not
start. Export the first one once, with the environment of
[DetectObjects](#detectobjects), and download the other two into the same folder
(git ignores it; the pose model is also AGPL-3.0):

```bash
cd models
~/yoloe/bin/yolo export model=yolo26m-pose.pt format=onnx imgsz=480,640 simplify=True
zoo=https://huggingface.co/opencv
wget $zoo/face_detection_yunet/resolve/main/face_detection_yunet_2023mar.onnx
wget $zoo/face_recognition_sface/resolve/main/face_recognition_sface_2021dec.onnx
```

The `find_person` mission looks around for somebody, says so and follows that
person with the head for 20 s. The worlds have no people, so with Gazebo running
add one first; then drag it in the Gazebo window to see the head follow it. Drag
it in short steps, under half a metre: Gazebo moves it at once when you release
the mouse, and nobody walks 1 m in an instant, so after a long drag it counts as
another person, with a new `track_id`:

```bash
ros2 run ros_gz_sim create -name person -file model://person_standing -x -2.0 -y 1.2
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: find_person}"
```

`Gaze answered code 1` in the log is `TARGET_LOST`: nobody saw that `track_id` for
2 s. The mission then looks around again, twice at most, and follows whoever it
sees, without knowing whether it is the same person. If nobody comes back, Justina
says so and the mission ends well; it fails only if she never sees anybody.

Every mode of the Goal waits up to `timeout_s` and shows the answer in
`/perception/result_image/compressed`. With `want_attributes` it adds the color of
the shirt, corrected as in [DetectObjects](#detectobjects).

| Mode | Does |
| --- | --- |
| 0 `FIND` | sees somebody, or the person of `track_id` or `who` |
| 1 `REGISTER` | takes ten images of the face of `track_id` (0: the closest person) and averages the sharp ones into `face_embedding` |
| 2 `MATCH` | recognizes the people that the knowledge base remembers, or only `who` |
| 3 `PHOTO` | cuts `track_id` (0: the closest person) out of the image, in `photo`, to ask [AskImage](#askimage) about it |
| 4 `HANDS` | answers `UNAVAILABLE`: it comes with Handover |

Once recognized, a person carries the `person_id` in `/perception/people` while the
`track_id` lasts, so `Gaze` can follow somebody by name. The faces take about 10 ms
of CPU and no VRAM, and it only looks at them during `REGISTER` and `MATCH`. When
the face is not visible (from behind, or farther than about 3 m) the answer is
`NO_FACE`.

The `meet_person` mission looks for somebody, asks for the name, learns the face and
says hello; `recognize_person` looks for somebody it has met and says the name. Both
work with the person of Gazebo:

```bash
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: meet_person}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: recognize_person}"
```

To look around, the head sweeps once level and once looking up, 20 seconds at most.
With the torso down the camera is at 1.24 m, and the face of somebody standing within
a metre is above the level image. In Gazebo, with the torso down, `recognize_person`
finds a person of 1.9 m from 0.6 m to 2.8 m away. `meet_person` raises the torso 30 cm
meanwhile, to talk face to face.

`min_face_score` (0.4, in `justina_knowledge/config/knowledge.yaml`) says how similar
two faces must be. It was measured with 300 people of
[LFW](https://huggingface.co/datasets/logasja/lfw), five of them registered at a time
with two photos each: it recognized 99.6 % of the faces of 42 pixels or more (up to
about 2 m) and 97.8 % of those of 28 pixels (3 m), and took 0.2 % of the strangers for
somebody it knew.

Meeting somebody twice does not register the person twice:

| Second `meet_person` | Result |
| --- | --- |
| another face, another name | both are remembered |
| same face, same name | the face is updated |
| same face, another name | the name is corrected, for example when Listen understood "Axel" instead of "Alex" |
| another face, same name | nobody is erased: Justina says that she knows somebody else with that name and asks again; if the second answer is also taken, she says so and the mission fails |

To correct a name the faces must reach `min_rename_score` (0.5), which is stricter
because a mistake takes the name from another person. In LFW, with five people
registered, about 1 in 50000 strangers reaches it, against 1 in 800 for 0.4, and so
do 90 % of the second photos of the same person at 2 m. Below it the person is
registered apart, with the new name; `/knowledge/forget_people` starts over.

## PerceivePlacement

PerceivePlacement tells where something fits on what the head camera sees. It is a
lifecycle node, `/perception/perceive_placement`, in the `perception_skills` process.
It moves nothing: point the head first, and it answers with up to 5 poses in the map,
best first, each at the height of its surface.

| Mode | Looks for |
| --- | --- |
| 0 `FREE_SPACE` | room on the surface with most of it: in front of the robot, or of the shoulder of `arm`, and with 10 cm to the objects for the hand, if there are, and 5 to the edge |
| 1 `NEXT_TO_CATEGORY` | room beside the objects of `category`; if there are none, or no room there, as `FREE_SPACE`, and the log says so |
| 2 `FREE_SEAT` | a seat with a back or an arm and nothing on it |
| 6 `INTO_CONTAINER` | the middle of the mouth of a bin or a basket, 20 cm over its rim: from there she lets go |
| 3 to 5 | answer `UNAVAILABLE`: they come with the Tasks that need them |

It uses only geometry: the heights of the depth image in a histogram give the
surfaces, and each surface becomes a grid of 2 cm seen from above. A place is free
only if the camera saw it empty, so what an object hides is not. Any `footprint`
is taken as the circle around it, whatever way the object turns, plus 2 cm.
Without `footprint` it is that of a can or a bottle. With `location_id: floor_here`
the surface is the floor. The mouth of a container is a closed rim with something at least 10 cm
deeper seen through it.

It shares the detector of DetectObjects (`/perception/detector`), loaded once while
any of the two Skills needs it. The detector tells the categories apart and marks
the objects that the depth does not see, such as cutlery or a glass.

The `find_space` mission of the [executive](#executive) uses it. To try it alone, with
`vision.launch.py` running:

```bash
ros2 action send_goal /perception/perceive_placement \
    justina_interfaces/action/PerceivePlacement "{mode: 1, category: drinks}"
ros2 action send_goal /perception/perceive_placement \
    justina_interfaces/action/PerceivePlacement "{mode: 2}"    # a free seat
```

It was measured with 180 real images of
[YCB-Video](https://huggingface.co/datasets/bop-benchmark/ycbv), tables crowded with
objects, tilting the camera pose about 1 degree at random. With every object marked, as
a perfect detector would, none of its 235 places for a can touched one. With no detector at all,
15 of 292 (5 %) did, all of them with parts lower than 1 cm of clamps and of a drill
lying down. So the detector must know the flat objects of the arena.

With `height`, it only looks at a surface within 10 cm of that height of the map, such as a shelf.
A chair seen from behind hides its
seat, and a low table with other furniture right behind it can pass for a seat.

## Gaze

Gaze (`/gaze`, C++) is the only node that moves the head. It serves one Goal
at a time: a Goal with equal or higher priority replaces the current one, a
lower one is rejected.

| Mode | Looks at | Ends |
| --- | --- | --- |
| 0 `FIXED` | the given `pan` and `tilt` | when it gets there |
| 1 `LOOK_AT_POINT` | `point`, in any frame | when it gets there |
| 2 `TRACK_PERSON` | the head of `person_id` in `/perception/people` | `TARGET_LOST` after 2 s without the person |
| 3 `LOOK_AT_NAV_GOAL` | the end of Nav2's `/plan` | when canceled or replaced |
| 4 `LOOK_ALONG_PATH` | the floor 1.5 m ahead on `/plan`; without a plan, where the base moves | when canceled or replaced |
| 5 `SCAN` | one sweep between the pan limits at `tilt` | at the end of the sweep |
| 6 `GUIDE` | the path, with a glance at `person_id` every 3 s | when canceled or replaced |

After a Goal succeeds the head stays there for `hold_time_s` (10 s), so the
Task can use the camera, and then goes back to `idle_pose`. When a Goal is
canceled or loses its target it goes back at once. The parameters are in
`justina_gaze/config/gaze.yaml`. The executive starts Gaze with the missions;
to try it alone, with Gazebo running:

```bash
ros2 launch justina_gaze gaze.launch.py use_sim_time:=true
ros2 action send_goal --feedback /gaze justina_interfaces/action/Gaze \
    "{mode: 1, point: {header: {frame_id: base_footprint}, point: {x: 1.0, y: 1.0, z: 0.8}}}"
```

## FollowPerson

`/navigation/follow_person` drives 1 m behind a person until it is canceled or loses the
person. It takes who from `/perception/people`, so PerceivePeople must be active, and drives
with Nav2: each time the person walks 20 cm it sends the goal again and Nav2 goes on without
stopping. The goal is on the way that the person walked, which goes around the corners and
through the doors. The camera marks the person in the costmaps, so the Skill also clears them
where the person has already passed.

Out of sight it goes to where the person was last, waits there `lost_timeout_s` and ends with
`LOST`. A person that comes back near there with another `track_id` counts as the same one,
unless both were seen together before.

The Skill does not move the head. The `Follow` subtree does: it follows the person with
`Gaze`, looks from side to side while the person is out of sight, and listens until somebody
says "stop". If the Skill loses the person, she asks the person to come back, twice at most.
The `FollowPerson` Task adds who to follow, where to find that person, and where to stop.

To try it in Gazebo, put a person that walks along `justina_gazebo/config/person_routes.yaml`,
once around the lab:

```bash
ros2 launch justina_gazebo person.launch.py speed:=0.4   # m/s
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: follow_person}"
ros2 service call /person/walk std_srvs/srv/Trigger      # when she says that she is ready
```

The robot drives at 0.5 m/s at most and people walk at about 1 m/s: she falls behind
somebody who does not wait for her, and catches up when they stop. That limit is for the
tip-over tests to raise (see the speeds in `nav2.yaml`, and in `real_robot.yaml` those
of the robot with the torso up).

## Manipulation

Manipulation (`/manipulation`, C++) is the only node that moves the arms, the grippers
and the torso. It serves two Actions, one Goal at a time (a second one ends with
`ARM_BUSY`), and canceling a Goal stops the arms where they are. The next
Goal waits until they are still, up to 1 s: MoveIt does not execute a plan that begins
where the arm no longer is.
[MoveIt](https://moveit.ai) plans the motions around the robot itself and around what
the head camera sees, so look at the place before moving an arm there: MoveIt takes what
the camera has not seen as free.

The executive starts Manipulation with the missions. To try it alone, with Gazebo
running:

```bash
ros2 launch justina_perception perception.launch.py use_sim_time:=true
ros2 launch justina_manipulation manipulation.launch.py use_sim_time:=true
```

Without Gazebo, `ros2 launch justina_bringup justina_bringup.launch.py hardware:=mock`
starts a robot that obeys at once, and then `use_sim_time` is not needed.

### DetectCall

DetectCall tells when somebody calls Justina, by her name or with "excuse me" or "hey robot". It is the
lifecycle node `/hri/detect_call`, and it has no action: while it is active, it publishes each call on
`/hri/attention`. Silero cuts the phrases, as in Listen, and a small Whisper (`base.en`, on the
CPU) says what each one is. It does not hear while she talks or while Listen waits for an answer. The
phrases are in `hri.yaml`, with `match_threshold` and the `hint` for Whisper. The log says what it heard, also if it was not a call.

```bash
ros2 topic echo /hri/attention        # and call her
```

Measured with synthetic voices, two in English and five in Spanish that only say "Justina" or "hey Justina", and 45
other phrases:

| Recording | Calls in English | "Justina" with a Spanish accent | False alarms |
| --- | --- | --- | --- |
| no noise | 20 of 20 | 48 of 60 | 0 in 3 minutes |
| steady noise, 5 dB below the voice | 20 of 20 | 47 of 60 | 0 in 3 minutes |
| four people talking, 5 dB below the voice | 9 of 20 | not measured | not measured |

A name that rhymes, such as Cristina or Martina, often sounds like a call; if nobody answers her, she goes on.

Real voices and the noise of the motors are not measured yet. With the microphone of the robot, record some calls
with the base moving, and then some minutes of talking without a call:

```bash
arecord -f S16_LE -r 16000 -c 1 calls.wav
python3 src/justina_capabilities/justina_hri/tools/measure_calls.py calls.wav talk.wav
```

### Named poses

`/manipulation/move_to_named_pose` takes the robot to a pose of
`justina_bringup/config/poses.yaml`:

| Pose | Moves |
| --- | --- |
| `ready` | arms folded in front, torso at 25 cm: the pose at start-up |
| `navigate` | the same arms with the torso at 5 cm, to drive |
| `raised` | the hands above a table, with the arms open to the sides: for `pick` when there is no way close to the body |
| `over_edge` | the hands level over the near edge of a table, on the way to an object and back |
| `carry` | the hands level against the body, with an object or to arrive at a table, with the torso at 25 cm; it needs 20 cm or more. Pick and Place go up to 30 cm if the table asks for it |
| `greet` | only the torso, to 30 cm: to talk with a person who stands |
| `point` | only the right arm, stretched ahead: to point at what the base faces. It needs some 70 cm free |

With `arm` 1 (left) or 2 (right) only that arm moves. The head of a pose is ignored,
because it belongs to Gaze.

```bash
ros2 action send_goal /manipulation/move_to_named_pose \
    justina_interfaces/action/MoveToNamedPose "{name: greet}"
```

The torso takes 9 s from `navigate` to `carry` (12 s from one end to the other), so the missions do not wait for it:
`meet_person` raises it while Justina looks for the person, and the `Navigate` subtree
lowers it while the robot is already leaving, slower as long as the torso is up
(`stability_guard`).

### Pick

`/manipulation/pick` takes an object that DetectObjects found, given its pose and size. It
uses the free arm on that side, or the other one if that cannot. What is taller than 8 cm
is taken from the front and the rest from above, up to 12 cm wide. The hand goes up against
the body (pose `carry`), over the edge of the table (`over_edge`) and to 7 cm before the
object, advances in a straight line and closes. Pick plans all of that before it moves
anything, for one grasp after another and for both arms, and takes the first with the
whole way free.

If there is none it answers `PLAN_FAILED` with the arm that it would use, without having
moved. With `may_open_arm` it goes through `raised` instead, which takes the elbow up to
25 cm out of the body. The head has to look to that side first: what the camera has not
seen counts as free. The `PickLooking` subtree does both things, and while Pick works it
keeps the head turned a little to the side of the arm, with the object in sight.

The way back is the same in reverse: up 5 cm with the arm while the torso goes up, over the
edge of the table with the elbow closed (pose `over_edge`), and against the body (pose
`carry`). Pilz (PTP) moves all the joints straight to each pose, so from the same place it
is the same motion. If something is in the way, OMPL looks for another way to the same
pose, which may tilt the object, and the log says so. The object takes its estimated size
plus 2 cm around, and a flat box takes the place of the part of the table that the arm
hides from the camera. What stands up is always taken with the hand level, as in those
poses: held with the hand tilted, it turned on the way and fell when Place left it. If the
arm cannot bring the object back, Pick answers `NOT_FOLDED` and `PickLooking` looks at
that side before looking for another way.

The base does not move until the arm is folded, because Nav2 does not know where the hand is. Only if there is
no way to fold it in front of the table, `PickLooking` takes the base 40 cm straight back first.

The hand passes over the edge with the torso up, and only then the torso goes down to the
object, while the arm goes in front of it; if something is in the way of both at once, first
the arm and then the torso. Every 5 cm take 2 s down and 2 s up again, so Pick tries heights
in steps of 5 cm, the highest first, until one arm reaches; the log says both heights. The
farther the object, the lower the shoulder has to be, so `StandInFront`
asks for 50 cm. She really stops 57 to 61 cm from it, because she never goes more than 8 cm
closer to the furniture than its place, and there the torso goes down to 15 or 20 cm for
what is on a table. The torso stays up at the end, and the `Navigate` subtree lowers it.
Canceling leaves the arm where it is: fold it (`navigate`) before driving.
The `pick_object` mission of the [executive](#executive) uses it.

In `navigate` the hands are at the height of a table, about 10 cm from its edge, and an
arm that touches something cannot plan. So `ApproachObject` arrives with both arms in
`carry`, 19 cm farther back. If Pick fails, `TakeObject` steps back 15 cm, stands in front
of the object again and tries once more.

The two routes, the speed with an object in the hand and the sizes that decide the grasp are
in `justina_manipulation/config/manipulation.yaml`.

The arms are short: from the front of a table they reach about 35 cm past its edge.
Farther than that Pick answers `NO_IK`.

Only the angle of the fingers says whether there is something in the gripper: if they
close completely, there is not. Pick looks at it when it closes, after lifting and with
the arm folded, and answers `GRASP_FAILED` if the object is gone. After that
`/manipulation/status` keeps watching it and says what each arm holds. So it does not
notice what is thinner than about 3 cm (it answers that the gripper closed on nothing), nor
that it took the wrong object.

To take the object from the robot, open its gripper:

```bash
ros2 topic echo /manipulation/status
ros2 action send_goal /gripper_left_controller/gripper_cmd \
    control_msgs/action/ParallelGripperCommand \
    "{command: {name: [gripper_left_left_finger_joint], position: [0.6]}}"
```

### Place

`/manipulation/place` leaves upright on a surface what a gripper holds. It takes the places
that PerceivePlacement found, where the base of the object goes, best first, and uses the
first one that the arm reaches with the whole way free. Like Pick, it plans everything
before it moves anything: if there is no such place, it answers `NO_IK` or `PLAN_FAILED` and
still holds the object.

The way is the way back of Pick in reverse: the torso up, the object against the body
(`carry`), over the edge of the table (`over_edge`) and above the place. If the torso has
7 cm or more to spare there, it goes down while the arm goes in: on a shelf, the hand would
meet the one above. Then only the
torso goes down, so the object descends in a vertical line, and the gripper opens 5 mm over
the surface. The object keeps the tilt that it had when it was taken, whatever the hand
does. The empty hand leaves backwards, the torso goes up again and the arm goes
against the body (`carry`), and folds if the table lets it. The empty hand closes
meanwhile, to 9 degrees so it does not press, as after a Pick that takes nothing and
after any named pose.

The arm never opens to the side, neither with the object nor on the way back. If something
gets in the way of folding after leaving the object, the arm stops there and Place answers
`NOT_FOLDED`: `PutDown` then looks at that side, for MoveIt to know what is there, and
folds it by any free way.

In front of a table there is no room to bring the object against the body, so do it before
arriving. The `CarryTo` subtree does: it is `Navigate`, but with less than 3 m left it goes
to the pose `carry`, and if the whole way is shorter the torso does not go down. With half
a metre left the base waits until the arm is there: the torso is slow, and beside the table
the object would come up under its edge. Both arms come in while the torso goes up, from
10 cm on, because lower than that they touch the base. If the arm cannot get there, she does not go to
the table. Then `PutDown` (`trees/subtrees/put_down.xml`), with the robot
stopped, looks for room and leaves the object there, with the head turned a little to the
side of the arm, as in `PickLooking`. If Place answers that the arm cannot get to any of
the places, the robot moves in front of the best one with `FaceObject`, 59 cm from it so
that a tall object passes over the edge (52 cm for a bin: the lower the hand, the less it
reaches), looks again and tries up to twice more. If the
robot already touches something (`COLLISION`), no arm can move, so the base first goes
back 30 cm. The `carry_object` mission uses both, through `LeaveObject`
(`trees/subtrees/leave_object.xml`).

### Handover

`/manipulation/handover` receives a bag from a person (`direction: 1`) and leaves it on the
floor (`direction: 2`). It uses the left arm unless told otherwise.

```bash
ros2 action send_goal --feedback /manipulation/handover \
    justina_interfaces/action/Handover "{direction: 1}"
ros2 run justina_gazebo give_bag       # only in Gazebo: puts a bag in the hand
ros2 action send_goal /manipulation/handover justina_interfaces/action/Handover "{direction: 2}"
```

The hand waits still in front of the robot (pose `handover`) and the person comes to it: the
rulebook does not let the robot reach for the bag. The hand is on its side, with one finger over the
other, so the handle hangs from the one below. The grippers do not feel, and a handle is
too thin for the fingers to notice it, so the head camera tells whether there is a bag: it counts
the points of `/perception/points_filtered` from 12 to 40 cm under the hand. **The head has to look
at the hand**, as the `TakeBag` subtree does. The feedback says the step:

| `step` | What happens |
| --- | --- |
| `ready` | the hand is open and waits, 20 s at most (`handover_timeout_s`) |
| `detected` | the bag has been there for 1 s: she warns, and the hand closes 6 s later (`close_delay_s`) |
| `close` | the hand closes; if 2 s later the bag is not there, it opens and waits once more |

From then on that arm does not move, whatever `MoveToNamedPose` says: the torso and the
other arm do. To leave the bag, the hand goes down (pose `drop`) and opens. It stays there: go
back 30 cm before folding the arm, as `LeaveBag` does, or it pulls the handle.

### MoveIt

`justina_moveit_config` has what MoveIt needs: the groups and the links that may touch
(`justina.srdf`), the speed limits, the inverse kinematics (pick_ik) and the head
camera (`sensors_3d.yaml`). `move_group.yaml` has the margin around the robot and the
tolerances of the motions. After changing
the URDF, find again which links can touch (about a minute) and replace the last block of
`justina.srdf` with the one of the new file:

```bash
cd src/justina_robot
xacro justina_description/robots/justina.urdf.xacro > /tmp/justina.urdf
ros2 run moveit_setup_assistant collisions_updater --urdf /tmp/justina.urdf \
    --srdf justina_moveit_config/config/justina.srdf --output /tmp/new.srdf \
    --default --always --trials 1000000
```

## Executive

The executive serves `/executive/run_mission` (`justina_interfaces/RunMission`)
and runs one mission at a time: a behavior tree in
`justina_executive/trees/missions/<mission>.xml`, ticked every 50 ms. Its
BT nodes live in `justina_bt_nodes`, except `CompilePlan`, `AmendPlan`, `AddOrder`, `AmendOrders`, `ReadTask`, `AddRoute`, `ScheduleOrders`, `NextReport` and `RunPlan`:

| Node | Does |
| --- | --- |
| `PrepareSkill skill state` | takes a Skill to `inactive` or `active` through its lifecycle, without blocking the tick |
| `ReleaseSkill skill` | hands a Skill back to its profile's keep (hot, warm or cold) once no Task needs it |
| `Say template_key slots text interrupt` | calls the Say Skill; activates it first if nobody did |
| `Listen mode vocabulary timeout_s` | calls the Listen Skill; outputs `text`, `entity_id`, `code` |
| `DetectSound sound_class timeout_s` | waits with the DetectSound Skill until a `doorbell` or a `knock` sounds; fails if it does not |
| `Interpret mode text task_schema` | calls the Interpret Skill; `plan` outputs `plan`, `code` and `explanation`, with the TaskCatalog as `task_schema` unless told otherwise, `amend` takes the `current_plan` and outputs the `patch` for `AmendPlan`, and `answer` outputs `answer`, for `Say` |
| `CompilePlan plan` | checks the plan of `Interpret`; outputs `checks` and `tree`, both for `RunPlan`, and its `summary`, for `Say`, or `code` and `explanation` if it cannot be done |
| `AmendPlan plan patch` | puts the change of `Interpret` in a plan that somebody interrupted; outputs the same as `CompilePlan`, with only what is left to do in `tree`, and `leftover` and `leftover_place`, what she holds and the order does not want any more |
| `AddOrder plan count orders` | puts the plan of an order with those that she already has |
| `AmendOrders orders patch` | `AmendPlan` for several orders: the change is only for one of them, and it fails with `code` 6 if it may be for several; outputs all of them, `amended`, and what is `pending`, for `ScheduleOrders`. Without `patch`, nothing changes |
| `ReadTask pending index` | outputs where one of those Tasks starts and ends, `from` and `to`, and its `object`; fails after the last one |
| `AddRoute index from start to end routes` | keeps the places of that Task and their poses |
| `ScheduleOrders orders pending routes` | puts what is pending in the order of the shortest way; outputs the `tree` that does it, for `RunPlan`. If a Task fails, or does not fit any more before `{@deadline}`, it goes on with the other orders |
| `NextReport` | takes the first of `{@reports}`, what she says when she comes back; outputs `template_key` and `content`, or fails if there is none |
| `RunPlan tree` | runs a tree of `CompilePlan` and ends like it; `checks` only asks the knowledge base if the plan can be done. The plan sees the global entries of the mission, such as `{@operator}` |
| `DetectObjects queries want_attributes max_results` | calls the DetectObjects Skill; outputs `detections`, `count` and the best one's `object`, for `Pick`, `position` and `object_id` |
| `PerceivePeople mode who track_id timeout_s want_attributes` | calls the PerceivePeople Skill in mode `find`, `register`, `match` or `photo`; outputs `people`, `count`, the closest one's `person_id`, for `Gaze`, `face_embedding` and `photo` |
| `AskImage image question` | calls the AskImage Skill about an image, such as the `photo` of `PerceivePeople`; outputs `answer`, for `Say` |
| `AddObjects detections` | adds to `seen` the objects of a view that are not there yet, and outputs `count`: to count the objects of several views. An object seen twice is what the view with the best score says |
| `KeepObjectsOn objects surface radius height` | the objects that are on that table or shelf, in `kept` |
| `LoopObjects queue` | runs its child with each object of `seen` in `value` |
| `ReadObject object` | outputs `object_id` and `position` of an object of `LoopObjects` |
| `NextPerson people wanted near seen` | takes the closest of `people`, from `PerceivePeople`, that fits a description or a name and is not in `seen` yet; outputs `person_id`, `position`, `count`, and `needs_asking` if only the person can tell the name |
| `PerceivePlacement mode category size location surface arm_used` | calls the PerceivePlacement Skill in mode `free_space`, `next_to_category`, `free_seat` or `into_container`; outputs the best `pose`, the same as `position`, for `Gaze`, and all the `candidates` |
| `RememberPerson person_name face_embedding role favorite_drink description` | tells the knowledge base whose face it is |
| `ForgetPeople` | makes the knowledge base forget everybody: a new test has other people |
| `ResolveLocation spoken kind` | asks the knowledge base where a place is; outputs `pose`, `display_name` its `location_class` and, for furniture, `surface`, or, for a cabinet, `shelves`, for `LoopString` |
| `GetDestination object` | asks the knowledge base where an object goes when she tidies up; outputs `object_name`, `location`, maybe a shelf, `within_reach`, where the arm can leave it, `location_name` and `similar`, what is already there |
| `GetSearchPlan object room needs_surface` | asks the knowledge base where to look for an object; outputs `locations`, best place first, for `LoopString`. With a `room`, also the rest of its tables |
| `UpdateObject object state owner` | tells the knowledge base where an object is now: `at_location`, `held_by_robot`, `held_by_person` or `missing`; never fails |
| `Gaze mode ...` | points the head with the Gaze Skill: `look_along_path`, `look_at_point`, `track_person`... |
| `MoveToNamedPose pose arm` | takes the arms and the torso to a pose with the Manipulation Skill; outputs `code` |
| `Pick object arm may_open_arm` | takes what `DetectObjects` found with the Manipulation Skill; outputs `arm_used`, `code` |
| `Handover direction arm` | `receive`: opens the hand and waits for a person to hang a bag there; `drop`: leaves it on the floor. With the Manipulation Skill; outputs `step`, to know when to speak, and `code` |
| `Place placements arm` | leaves what a gripper holds in one of the `candidates` of `PerceivePlacement`, with the Manipulation Skill; outputs `arm_used`, `code` |
| `IsHolding object` | succeeds if a gripper holds the object, or any without `object`; outputs `arm_used` |
| `FaceObject place position` | moves the pose of a place sideways until the object is in front of the nearest arm, or of `arm_used`, and with `distance` (m) until the object is that far ahead; outputs `pose`, and `beside`, a point next to the object on the side of that arm, for `Gaze` |
| `FollowBehind person_id follow_distance` | calls the FollowPerson Skill, until it is halted; outputs `following`, who it follows now, and `is_in_sight`; fails if it loses the person |
| `IsNear pose place distance` | succeeds if the two poses are less than `distance` (m) apart |
| `HasWord text words` | succeeds if one of the words, split by `;`, is in what `Listen` heard |
| `GetRobotPose` | outputs in `pose` where the robot is, for example to come back |
| `WaitForCall` | waits until somebody calls her, on `/hri/attention`; DetectCall has to be active |
| `WaitForDoor distance timeout_s` | waits until the laser sees nothing wide closer than `distance` (m) in front of the robot |
| `StartClock minutes` | starts the time of a test; outputs its `deadline` |
| `HasTime deadline seconds` | succeeds if there are `seconds` left before the `deadline` |
| `FacePoint robot point distance` | outputs in `pose` where to stand to look at a point from `distance` (m); without it, the robot only turns |
| `BackUp distance` | takes the base straight back with Nav2; fails if there is something behind |
| `NavigateTo goal` | calls Nav2's `navigate_to_pose`; `goal` is a pose or `x;y;yaw` in the map |

A mission drives with `<SubTree ID="Navigate" goal="{goal}"/>`
(`trees/subtrees/navigate.xml`), which runs `NavigateTo` with the head looking
along the path, the arms folded and the torso down. To take an object it uses
`ApproachObject` (`trees/subtrees/approach_object.xml`): with less than 3 m left it
raises the torso and looks for the object, and when it sees it, it drives to the pose
`FaceObject` gives, 50 cm from the object. If she arrives without seeing it, she looks from side to
side of the table. Then `PickLooking` (`trees/subtrees/pick_looking.xml`) takes it. The
pose of a place only takes the robot there: save it close to the table and facing it.

What a person can ask for is a Task. `justina_executive/config/tasks.yaml` describes each
one for `Interpret`, with the words to say it (`narration`), and `trees/tasks/` has its tree, with
the same name and the arguments as ports:
`<SubTree ID="BringObject" object="coke" source="" destination="desk"/>`. The names are those of the
knowledge base, and an empty argument is one that nobody said: here, where she
last saw the object, or its usual places. She may also take it knowing only the room: then she
goes to its tables one by one. An argument with `needs_surface` is a place where she takes or leaves the object: if
it has none, she says so before asking whether the plan is right. A plan is a
sequence of Tasks, and stops at the first one that fails. To add a Task, write its entry in
`tasks.yaml` and its tree, and include the tree in `trees/tasks.xml`.

The Tasks with people use `GoToPerson` (`trees/subtrees/go_to_person.xml`): she goes to the place, looks
around for somebody who fits, comes up to 1.2 m and, if the order has a name, asks "are you Alex?",
because she does not know the faces of the people of an order. On the way she looks at the path and not
at the face, to see the tables; if she cannot get there, she turns to the person and talks from where she
is. To try them with the `gpsr` mission, put a
person where she sees it from the hallway:

```bash
ros2 run ros_gz_sim create -name person -file model://person_standing -x -4.4 -y 1.0
```

| Say | What she does |
| --- | --- |
| "tell me how many drinks are on the white table" | turns the head along the table, counts each object once and comes back to say it |
| "how many people are standing in the hallway" | turns the head from side to side, counts each person once and comes back |
| "what time is it" | answers there |
| "find the person in the hallway and tell them what day it is" | looks for the person and says it |
| "answer the question of the person in the hallway" | looks for the person, asks for the question and answers it |
| "find Alex in the hallway and guide them to the fridge" | asks for the name, goes to the fridge, turns around and waits for Alex |

For the last one, drag the person to the robot when she arrives, less than 2.5 m away; she waits for 40 s. While she
drives she cannot see who walks behind her (the head turns 90 degrees), so she only makes sure at the
end. When she counts, she does not see who is behind her either.

`gpsr` goes to `instruction_point`, a place of the arena file, and does up to three orders one by one
(`TakeOrders`, in `trees/subtrees/take_orders.xml`); after each one she comes back. If a plan fails she says so and goes on. After 10 s of silence
she asks again, and a minute of silence counts as one try. After three tries without a plan she asks for another operator, as the rulebook allows, and after three more
she skips the order. "Nothing, thank you" ends the mission, once the person says yes to "do you need nothing else?".

While she does an order, a person may call her to change one thing of it, as the rulebook of GPSR
says (`DoPlan`, in `trees/subtrees/do_plan.xml`). Say "Justina" or "excuse me", and [DetectCall](#detectcall) hears it. Without a microphone, call her by hand:

```bash
ros2 topic pub --once /hri/attention justina_interfaces/msg/Attention "{phrase: Justina}"
```

She stops, asks "Yes? How can I help you?", and after "bring the chips instead" says the new order, asks if it
is right and goes on from where she was. With the coke in the hand, a new place is only another place to go to; for
another object, she first puts the coke back where she took it from. While she takes or leaves an object she
says "One moment, please" and finishes that first, because the arm is over the table. If nobody speaks, or
nothing changes, she goes on with the same order and listens again, because it may have been a false alarm. After a change, she
does not listen any more until the next order.

`gpsr_together` listens to the three orders first, and confirms each one (`TakeOrdersTogether`, in
`trees/subtrees/take_orders_together.xml`). Then she does them all and comes back only once, to say what she counted or found out. If one fails she leaves only
that one, and says which at the end.

She mixes the three orders to walk less (`PlanTheWay`, in `trees/subtrees/schedule_orders.xml`): she may take the coke,
count the people of the hallway on the way, and then leave the coke, or carry one object in each hand. She keeps the
order of what depends on each other, such as to count the drinks of a table and then take one, and never guides or
follows somebody with an object in the hand. The log says what she chose: `orders together: pick up the coke...`.

Somebody may call her to change an order, as in `gpsr` (`DoTogether`, in `trees/subtrees/do_together.xml`). The change is
only for one of the three, the one that the person names: "take the apple to the desk instead". If it may be for two,
as in "take it to the desk", she asks which one. Then
she plans again the way for what is left, from where she is.

The 7 minutes start with the mission. Before each Task she checks if there is time to do it and go back, with the
`seconds` of `config/tasks.yaml` and the `speed` of `ScheduleOrders` (0.15 m/s in a straight line, as in Gazebo:
measure both on the robot). If not, she leaves that order, goes on with the others, and says so at the end. What she
holds she always leaves in its place.

To try it, ask for "take the coke from the
white table to the dining table", "tell me how many people are in the hallway" and "what time is it".

In the competition she starts outside, facing the closed door. `gpsr_from_door` first waits for the
laser to see it open, and then does the same, and `gpsr_together_from_door` is the same for `gpsr_together`. To try it in Gazebo, run it where the robot appears, 60 cm from the
side of a table that plays the door: she says that she is waiting. Then right-click that table, Remove, and she starts.

Which lifecycle node is each Skill, and the VRAM its model takes, comes from
`skills.<name>` in `justina_executive/config/executive.yaml`. The same file
has one profile per test (`profile:=<name>` at launch) that says what each
Skill keeps while no Task needs it:

| Keep | State | Next use |
| --- | --- | --- |
| `hot` | Active all the time | immediate |
| `warm` | Inactive: model loaded | milliseconds (activate) |
| `cold` | Unconfigured: model freed | seconds (configure loads the model) |

While no mission runs, the executive takes every Skill to its keep; during a
mission, `ReleaseSkill` does it for one Skill. Before loading a Skill that
does not fit in `vram_budget_mb`, the executive unloads Inactive Skills that
are not hot. Skills with the same `model` share it, so its VRAM counts once. The
`vram_mb` values are estimates until they are measured on
the Aurora. The `demo` mission greets, drives
to the hallway of the lab while saying so, and says it arrived. The
`voice_goto` mission asks where to go, listens for a place of the knowledge
base ("the fridge", "the white table", "the entrance"...) and drives there. The
`find_object` mission drives to the white table, finds the coke and turns the
head to it, `pick_object` takes it, `carry_object` also leaves it on the computer desk,
`carry_object_far` takes the chips to a desk 5 m away, and
`find_space` looks on the white table for room for a can next to the drinks; the five need
`detector.onnx` (see DetectObjects). The `understand` mission asks for an order and says the
plan it would follow, asks if it is right, and does not move (see Interpret). The `gpsr` mission also does it:
say "take the coke to the desk". With `profile:=gpsr` the language model is always loaded.
The `hri` mission receives two guests (see [HRI](#hri)), and `pick_and_place` looks at a table and a
cabinet (see [Pick and Place](#pick-and-place)):

```bash
ros2 launch justina_executive demo.launch.py   # Gazebo, Nav2, knowledge, hri, executive
# once Nav2 says 'Managed nodes are active':
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: demo}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: voice_goto}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: find_object}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: pick_object}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: carry_object}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: carry_object_far}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: find_space}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: understand}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: gpsr}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: gpsr_from_door}"
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: hri}"
ros2 topic echo /executive/status
```

Say and Listen start unconfigured in the demo and the executive brings them
to the profile's keep: with `profile:=default` Say is hot and Listen warm, so
Whisper loads while Nav2 starts; with `profile:=low_vram` Listen is cold and
the mission's `PrepareSkill` loads it (a few seconds). Each mission's tree is built the first time it runs and then
reused, so restart the executive after editing a mission's XML. To watch the tree live, connect Groot2 to port 1667
(`groot_port`, 0 turns it off); of a plan it only shows `RunPlan`. To read the trees without the robot, open
`trees/justina.btproj` in Groot2: it has the ports of every node.

### HRI

The `hri` mission is the Human Robot Interaction Challenge: Justina waits for the
doorbell where the test starts, goes to the entrance, asks each guest for the name and the
favorite drink, takes the guest to the living room and points at a free seat. She tells the
second guest how the first one looks, with [AskImage](#askimage), and then introduces them to
each other, looking at who listens.

```bash
ros2 launch justina_executive demo.launch.py profile:=hri
```

It needs in the arena file:

- the place `entrance`, facing who arrives: a guest is whoever stands within 2.5 m of it.
- the room `living_room`, with a search pose that sees the seats from 1 to 3 m. She turns
  the head up to 45 degrees to each side, and leaves out the seats that are taken.
- `guest_names` and `drink_names`: write here the ones that the referees announce. The
  fewer there are, the better she tells them apart.

A name or a drink that she does not understand in three attempts does not stop the test:
she says "our first guest". She looks for the face of each guest, first in the seat that
she offered and then all around for 10 seconds. If she does not find it, she talks to
whoever is in that seat. Two people with the same face, as two `person` in Gazebo, are one
for her: the first of them is always found by the seat.

The rulebook only rings the doorbell while she waits where she started, so she goes back
there for the second guest. If she does not hear it in 30 seconds, she goes to the entrance
anyway. Without `yamnet.onnx` she does not wait.

After the introductions she asks the second guest for the bag (see [Handover](#handover)) and
asks the host to stand in front of her. She follows the first person that she sees standing
there and leaves the bag where they say stop. Without a bag she follows the host all the
same. The hand with the bag is 25 cm in front of the base, and Nav2 does not know it: in the
arena, leave room at the turns of the way of the host.

In Gazebo, put the bag in her hand when she says that it is open, and the host in front of her
when she asks for them:

```bash
ros2 run justina_gazebo give_bag                  # Enter when she says that she has it
ros2 run ros_gz_sim create -name host -file model://person_standing -x -1.9 -y 1.1 -Y 3.0
```

Still missing: the door. Until then somebody has to open it.

### Pick and Place

`pick_and_place` is the test 5.2 of the rulebook. For now she does not touch the tableware: she
waits for the door, says what each object on the dining table and on the work desk (the extra surface) is while she
looks at it, looks at the shelves of the pantry (the cabinet) and says where each object goes, "next to the drinks"
if there are drinks on that shelf. Then she takes what `tidy_to` sends to a `container` and drops it into
the trash bin, and puts away what goes to the cabinet, on a shelf that the arm reaches. In each trip she takes two objects,
one in each hand. [Export the detector](#detectobjects) first, or she takes one object for another: the log says "the
detector does not know" if one is missing.

```bash
ros2 launch justina_executive demo.launch.py scene:=pick_and_place profile:=pick_and_place
ros2 action send_goal /executive/run_mission \
    justina_interfaces/action/RunMission "{mission: pick_and_place}"
```

In Gazebo a table 60 cm in front of her plays the door. When she says that she is ready, right-click it, Remove, and
she starts.

The seven minutes start when the door opens: she does not start a step that does not fit in what is left, and a
step that fails does not stop the others. In the Setup Days, change the three places in
`trees/missions/pick_and_place.xml`, and the shelves and `tidy_to` in the [arena](#knowledge-base).

## Build and test with Docker

```bash
docker compose build
docker compose run --rm dev
# inside the container
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --executor sequential && colcon test-result --verbose
```

The image installs the dependencies of every `package.xml` with rosdep; the
repository is mounted at `/justina_ws`. Rebuild the image after changing a
`package.xml`.

Packages that Lyrical does not release yet (today only BehaviorTree.ROS2)
are listed, pinned, in `docker/underlay.repos`. The image builds them into an
underlay, `/opt/justina/underlay`, that every shell sources before the
workspace. `docker/behaviortree_ros2.patch` fixes a BehaviorTree.ROS2 bug: an
action node that is halted before its new goal is accepted, or just after its
goal ended, cancels a goal that is over and throws "Goal handle is not known
to this client", which ends the executive. To do the same on a host without Docker:

```bash
docker/build_underlay.sh ~/justina_underlay
source ~/justina_underlay/install/setup.bash   # instead of /opt/ros/lyrical
```

`compose.yaml` points Fast DDS at `docker/fastdds.xml`, which turns off type
propagation. With it on, a lost TypeLookup reply at startup left some
clients matched with only part of a server (the executive without NavigateTo,
the spawner without `load_controller`). Outside Docker, export
`FASTDDS_DEFAULT_PROFILES_FILE=<repo>/docker/fastdds.xml` too.

Gazebo and RViz open windows on the host's display. Allow the container to
use it once per session, on the host:

```bash
xhost +local:docker
```

The container renders on the GPU through `/dev/dri` (Mesa, AMD or Intel). To
render on an NVIDIA GPU instead, install the NVIDIA Container Toolkit and add
the override file:

```bash
docker compose -f compose.yaml -f compose.nvidia.yaml run --rm dev
```

Inside the container the workspace is `/justina_ws`, not your home: RViz
configs are under `/justina_ws/src`, for example
`src/justina_capabilities/justina_navigation/rviz/`.

## Continuous integration

`.github/workflows/ci.yml` runs the same build and tests on every pull request
and on `main`, inside the `ros:lyrical-ros-base` image, after building the
underlay with `docker/build_underlay.sh`. A second job builds the image of the
Robotino and runs `docker/robotino/test_network.sh`.
