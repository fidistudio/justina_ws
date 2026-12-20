# Development image for Justina: ROS 2 Lyrical with every dependency of the
# workspace already installed. The source is mounted, not copied, so the same
# image serves for building, testing and running the simulation.
#
#   docker compose build
#   docker compose run --rm dev
#
# CUDA and TensorRT come in later, together with the first Skill that uses
# the GPU.

ARG ROS_DISTRO=lyrical
FROM ros:${ROS_DISTRO}-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Only the package.xml files decide the dependencies, so this layer is rebuilt
# only when a package.xml changes. The build context is filtered by
# .dockerignore so that it holds just those files.
COPY src /tmp/deps/src
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths /tmp/deps/src --ignore-src -y \
       --rosdistro "${ROS_DISTRO}" \
    && rm -rf /tmp/deps /var/lib/apt/lists/*

WORKDIR /justina_ws

# Every new shell sees ROS and, once built, the workspace.
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
    && echo '[ -f /justina_ws/install/setup.bash ] && source /justina_ws/install/setup.bash' \
       >> /root/.bashrc

CMD ["bash"]
