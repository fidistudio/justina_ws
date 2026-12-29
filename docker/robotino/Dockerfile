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

# Only the package.xml files decide the dependencies, so this layer is rebuilt
# only when one of them changes. Skipped: the windows of RViz and the Xtion,
# which belong to the main computer.
COPY src/justina_robot/justina_bringup/package.xml src/justina_bringup/
COPY src/justina_robot/justina_controller_configuration/package.xml \
     src/justina_controller_configuration/
COPY src/justina_robot/justina_description/package.xml src/justina_description/
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths src --ignore-src -y --rosdistro "${ROS_DISTRO}" \
       --dependency-types buildtool --dependency-types build --dependency-types exec \
       --skip-keys "rviz2 joint_state_publisher_gui openni2_camera" \
    && rm -rf /var/lib/apt/lists/*

COPY src/justina_robot/justina_bringup src/justina_bringup
COPY src/justina_robot/justina_controller_configuration src/justina_controller_configuration
COPY src/justina_robot/justina_description src/justina_description
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# Both computers must agree on these two (see compose.yaml).
COPY docker/fastdds.xml /opt/justina/fastdds.xml
ENV FASTDDS_DEFAULT_PROFILES_FILE=/opt/justina/fastdds.xml
ENV ROS_DOMAIN_ID=42

COPY docker/robotino/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "justina_bringup", "robotino.launch.py"]
