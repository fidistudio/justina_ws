#!/usr/bin/env bash
# Build the packages of underlay.repos into an underlay, by default
# /opt/justina/underlay. The Docker image and CI both run it, then source
# <underlay>/install/setup.bash before building the workspace.
#
#   docker/build_underlay.sh [underlay dir]

set -euo pipefail

underlay=${1:-/opt/justina/underlay}
here="$(dirname "$(realpath "$0")")"
repos="${here}/underlay.repos"

mkdir -p "${underlay}/src"
vcs import --input "${repos}" "${underlay}/src"
# Only the library and its interfaces; the samples are not needed.
touch "${underlay}/src/BehaviorTree.ROS2/btcpp_ros2_samples/COLCON_IGNORE"
# RosActionNode keeps the last goal handle when a cached tree runs again, so
# halting it before the new goal is accepted cancels the old one and throws
# "Goal handle is not known to this client". Drop the patch once upstream fixes it.
git -C "${underlay}/src/BehaviorTree.ROS2" apply "${here}/behaviortree_ros2.patch"

# setup.bash reads unset variables.
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

rosdep install --from-paths "${underlay}/src" --ignore-src -y --rosdistro "${ROS_DISTRO}"

cd "${underlay}"
colcon build --merge-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
rm -rf build log
