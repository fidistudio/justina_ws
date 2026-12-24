# Development image for Justina: ROS 2 Lyrical with every dependency of the
# workspace already installed. The source is mounted, not copied, so the same
# image serves for building, testing and running the simulation.
#
#   docker compose build
#   docker compose run --rm dev
#
# The GPU is optional: with compose.nvidia.yaml the Skills that can use it
# (Listen, DetectObjects) run on CUDA; without it they fall back to the CPU.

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

# Listen recognizes speech with faster-whisper (CTranslate2), which also
# brings onnxruntime and the Silero VAD model. CTranslate2 loads cuBLAS and
# cuDNN at run time when there is a GPU, so their pip wheels go in too (about
# 2 GB) and ldconfig makes them visible. The models are downloaded now, so the
# robot never downloads at run time; HF_HUB_OFFLINE keeps it that way.
# A newer typing_extensions is needed and Debian's copy cannot be uninstalled,
# hence the first --ignore-installed.
ARG FASTER_WHISPER_VERSION=1.2.1
ARG WHISPER_MODELS="small base.en"
ENV JUSTINA_WHISPER_DIR=/opt/justina/models/whisper
RUN python3 -m pip install --no-cache-dir --ignore-installed typing_extensions \
    && python3 -m pip install --no-cache-dir "faster-whisper==${FASTER_WHISPER_VERSION}" \
       nvidia-cublas-cu12 "nvidia-cudnn-cu12==9.*" \
    && python3 -c "import nvidia.cublas.lib as b, nvidia.cudnn.lib as d; \
print(b.__path__[0]); print(d.__path__[0])" > /etc/ld.so.conf.d/nvidia-pip.conf \
    && ldconfig \
    && for model in ${WHISPER_MODELS}; do \
         python3 -c "from faster_whisper import download_model; \
download_model('${model}', cache_dir='${JUSTINA_WHISPER_DIR}')"; \
       done
ENV HF_HUB_OFFLINE=1

# DetectObjects runs its model with ONNX Runtime. The GPU package replaces the
# CPU one that Piper and faster-whisper bring (both install the same module)
# and also runs on the CPU. 1.26 is the last release built for CUDA 12, whose
# libraries Listen already needs; later ones would add those of CUDA 13.
ARG ONNXRUNTIME_VERSION=1.26.0
RUN python3 -m pip uninstall -y onnxruntime \
    && python3 -m pip install --no-cache-dir "onnxruntime-gpu[cuda,cudnn]==${ONNXRUNTIME_VERSION}"

# Packages that Lyrical does not release yet (BehaviorTree.ROS2), built from
# source into an underlay below the workspace. Rebuilt only when
# underlay.repos or the patch changes.
COPY docker/underlay.repos docker/build_underlay.sh docker/behaviortree_ros2.patch \
     /tmp/underlay/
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
