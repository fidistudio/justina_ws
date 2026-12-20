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

# Some rosdep keys install with pip (for example python3-sounddevice-pip).
# The container is ours alone, so pip may write to the system Python.
ENV PIP_BREAK_SYSTEM_PACKAGES=1

# Sound goes to the host's PulseAudio or PipeWire server through the ALSA
# pulse plugin; compose.yaml mounts the server socket.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       python3-pip libasound2-plugins alsa-utils \
    && printf 'pcm.!default { type pulse }\nctl.!default { type pulse }\n' > /etc/asound.conf \
    && rm -rf /var/lib/apt/lists/*

# Piper speaks for the Say Skill. It has no rosdep key, so it is pinned here,
# together with the default voice (see the README to install it on a host).
ARG PIPER_VERSION=1.9.2
ARG PIPER_VOICE=en_US-lessac-medium
RUN python3 -m pip install --no-cache-dir "piper-tts==${PIPER_VERSION}" \
    && python3 -m piper_tts.download_voices "${PIPER_VOICE}" \
       --download-dir /opt/justina/voices

# Packages that Lyrical does not release yet (BehaviorTree.ROS2), built from
# source into an underlay below the workspace. Rebuilt only when
# underlay.repos changes.
COPY docker/underlay.repos docker/build_underlay.sh /tmp/underlay/
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && /tmp/underlay/build_underlay.sh /opt/justina/underlay \
    && rm -rf /tmp/underlay /var/lib/apt/lists/*

# Only the package.xml files decide the dependencies, so this layer is rebuilt
# only when a package.xml changes. The build context is filtered by
# .dockerignore so that it holds just those files. With the underlay sourced,
# rosdep skips the packages it already has.
COPY src /tmp/deps/src
RUN source /opt/justina/underlay/install/setup.bash \
    && apt-get update \
    && rosdep install --from-paths /tmp/deps/src --ignore-src -y \
       --rosdistro "${ROS_DISTRO}" \
    && rm -rf /tmp/deps /var/lib/apt/lists/*

WORKDIR /justina_ws

# Every new shell sees ROS, the underlay and, once built, the workspace.
RUN echo "source /opt/justina/underlay/install/setup.bash" >> /root/.bashrc \
    && echo '[ -f /justina_ws/install/setup.bash ] && source /justina_ws/install/setup.bash' \
       >> /root/.bashrc

CMD ["bash"]
