#!/bin/bash
# Try the two computers without the robot: two containers of the image of the
# Robotino that share nothing but a virtual ethernet. One runs the hardware
# layer and the other listens, as the main computer does. The link is cut and
# mended to check that the data comes back alone.
#
#   docker/robotino/test_network.sh [image]
set -euo pipefail

image=${1:-justina-robotino:lyrical}
id=justina_test_$$
network=${id}_ethernet
robotino=${id}_robotino
main=${id}_main

cleanup() {
  docker rm --force "$robotino" "$main" > /dev/null 2>&1 || true
  docker network rm "$network" > /dev/null 2>&1 || true
}
trap cleanup EXIT

fail() {
  echo "FAILED: $1" >&2
  docker logs --tail 40 "$robotino" >&2
  exit 1
}

# Whether the main computer receives a new message of the joints in $1 seconds.
receives_joints() {
  docker exec "$main" /entrypoint.sh timeout "$1" \
    ros2 topic echo --once /joint_states sensor_msgs/msg/JointState > /dev/null 2>&1
}

# Pull out (down) or plug in (up) the ethernet cable of the Robotino. Not with
# 'docker network disconnect': it destroys the interface, which no cable does,
# and Fast DDS does not listen on one that appears after it started.
link() {
  docker run --rm --network "container:$robotino" --cap-add NET_ADMIN "$image" \
    ip link set eth0 "$1"
}

docker network create "$network" > /dev/null
docker run --detach --name "$robotino" --network "$network" "$image" \
  ros2 launch justina_bringup robotino.launch.py base:=false laser:=false joints:=mock > /dev/null
docker run --detach --name "$main" --network "$network" "$image" sleep infinity > /dev/null

receives_joints 60 || fail 'the joints of the Robotino do not reach the main computer'
echo 'ok: the joints reach the main computer'

# How many controllers of the Robotino are active, asked from the main computer.
active_controllers() {
  docker exec "$main" /entrypoint.sh timeout 10 ros2 service call \
    /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2> /dev/null \
    | { grep --only-matching "state='active'" || true; } | wc --lines
}

expected=7  # default_controllers.launch.py
# The joints arrive before the last controllers are up.
for _ in $(seq 30); do
  active=$(active_controllers || true)
  [[ $active -eq $expected ]] && break
  sleep 1
done
[[ $active -eq $expected ]] || fail "$active of $expected controllers are active"
echo "ok: the $expected controllers are active"

link down
! receives_joints 5 || fail 'the joints arrive without a network: the test proves nothing'
echo 'ok: nothing arrives with the link cut'

link up
receives_joints 30 || fail 'the joints do not come back when the link does'
echo 'ok: the joints come back alone'
