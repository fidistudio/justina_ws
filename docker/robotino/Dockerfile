# Image of the PC of the Robotino: only the hardware layer, already compiled.
# That PC has no copy of the repository, so everything it runs is in here.
#
#   docker build -f docker/robotino/Dockerfile -t justina-robotino:lyrical .
#
# The README tells how to take it to the robot.

ARG ROS_DISTRO=lyrical
FROM ros:${ROS_DISTRO}-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

WORKDIR /opt/justina

# To look at the network from inside; test_network.sh cuts it with ip.
RUN apt-get update \
    && apt-get install -y --no-install-recommends iproute2 \
    && rm -rf /var/lib/apt/lists/*

# The library that talks to the base, from Festo. Taken from the repository of
# the laboratory, pinned, because Festo has no package for this Ubuntu.
ARG FESTO_DEBS=https://raw.githubusercontent.com/Biorobotica-UNAM/Robotino/12caf39a8750bf4d1c32ef1cadff55ff349fc699/docker/robotino_pkgs
ADD --checksum=sha256:a4fdb236707cf2211fe8ec3c86c5caa2b7e30e6ebfdbe6a198f3b216860dafd5 \
    ${FESTO_DEBS}/rec-rpc_1.6.1_amd64.deb /tmp/festo/
ADD --checksum=sha256:a3371fa9caddc7a26226d75a36f52975c36885ca11d3815c3b5c02af008db896 \
    ${FESTO_DEBS}/robotino-api2_1.1.14_amd64.deb /tmp/festo/
ADD --checksum=sha256:704b07e475fec1de694fef0d6af668591831c48c04650694bdd84609a99c8fcc \
    ${FESTO_DEBS}/robotino-dev_1.0.3_amd64.deb /tmp/festo/
RUN apt-get update \
    && apt-get install -y --no-install-recommends /tmp/festo/*.deb \
    && rm -rf /tmp/festo /var/lib/apt/lists/*

# Only the package.xml files decide the dependencies, so this layer is rebuilt
# only when one of them changes. Skipped: the windows of RViz and the Xtion,
# which belong to the main computer.
COPY src/justina_robot/justina_base/package.xml src/justina_base/
COPY src/justina_robot/justina_bringup/package.xml src/justina_bringup/
COPY src/justina_robot/justina_controller_configuration/package.xml \
     src/justina_controller_configuration/
COPY src/justina_robot/justina_description/package.xml src/justina_description/
COPY src/justina_robot/justina_dynamixel/package.xml src/justina_dynamixel/
COPY src/justina_robot/justina_torso/package.xml src/justina_torso/
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths src --ignore-src -y --rosdistro "${ROS_DISTRO}" \
       --dependency-types buildtool --dependency-types build --dependency-types exec \
       --skip-keys "rviz2 joint_state_publisher_gui openni2_camera" \
    && rm -rf /var/lib/apt/lists/*

COPY src/justina_robot/justina_base src/justina_base
COPY src/justina_robot/justina_bringup src/justina_bringup
COPY src/justina_robot/justina_controller_configuration src/justina_controller_configuration
COPY src/justina_robot/justina_description src/justina_description
COPY src/justina_robot/justina_dynamixel src/justina_dynamixel
COPY src/justina_robot/justina_torso src/justina_torso
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && test -x install/justina_base/lib/justina_base/robotino_driver \
    && rm -rf build log

# Both computers must agree on these two (see compose.yaml).
COPY docker/fastdds.xml /opt/justina/fastdds.xml
ENV FASTDDS_DEFAULT_PROFILES_FILE=/opt/justina/fastdds.xml
ENV ROS_DOMAIN_ID=42

COPY docker/robotino/entrypoint.sh /entrypoint.sh
# ros2 launch stops its nodes in order on Ctrl-C, and "docker stop" sends the same.
STOPSIGNAL SIGINT
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "justina_bringup", "robotino.launch.py"]
