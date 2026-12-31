# Development image for Justina: ROS 2 Lyrical with every dependency of the
# workspace already installed. The source is mounted, not copied, so the same
# image serves for building, testing and running the simulation.
#
#   docker compose build
#   docker compose run --rm dev
#
# The GPU is optional: with compose.nvidia.yaml the Skills that can use it
# (Listen, DetectObjects, Interpret, AskImage) run on CUDA; without it they fall back to the CPU.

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
ARG WHISPER_MODELS="medium base.en"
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

# Interpret and AskImage run their language model in llama-server (llama.cpp), taken from the
# official image. It is built for CUDA 12 and uses the same pip wheels as Listen
# and DetectObjects, plus NCCL: it is for several GPUs, but llama.cpp does not
# load without it. With no GPU it runs on the CPU. The checks fail here, and not
# on the robot, if a library is missing (libcuda comes with the driver).
COPY --from=ghcr.io/ggml-org/llama.cpp:server-cuda12-v1.2.0@sha256:e9f4537d3414ae273e082ca8c75fef8f317d741d4e81a86dc43316c1b2110e33 \
     /app /opt/justina/llama.cpp
ARG NCCL_VERSION=2.32.7
RUN apt-get update \
    && apt-get install -y --no-install-recommends libgomp1 libssl3t64 \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir "nvidia-nccl-cu12==${NCCL_VERSION}" \
    && python3 -c "import nvidia.cuda_runtime.lib as r, nvidia.nccl.lib as n; \
print(r.__path__[0]); print(n.__path__[0])" \
       >> /etc/ld.so.conf.d/nvidia-pip.conf \
    && echo /opt/justina/llama.cpp > /etc/ld.so.conf.d/llama-cpp.conf \
    && ldconfig \
    && /opt/justina/llama.cpp/llama-server --version \
    && test -f /opt/justina/llama.cpp/libggml-cuda.so \
    && ! ldd /opt/justina/llama.cpp/libggml-cuda.so | grep 'not found' | grep -v 'libcuda\.so'

# The language model, 2.7 GB: Qwen3.5 of 4B in 4 bits (Apache-2.0), pinned by its hash.
ADD --checksum=sha256:00fe7986ff5f6b463e62455821146049db6f9313603938a70800d1fb69ef11a4 \
    https://huggingface.co/unsloth/Qwen3.5-4B-GGUF/resolve/e87f176479d0855a907a41277aca2f8ee7a09523/Qwen3.5-4B-Q4_K_M.gguf \
    /opt/justina/models/llm/
# Its eyes, 0.7 GB, for AskImage: without this file the model only reads text.
ADD --checksum=sha256:cd88edcf8d031894960bb0c9c5b9b7e1fea6ebee02b9f7ce925a00d12891f864 \
    https://huggingface.co/unsloth/Qwen3.5-4B-GGUF/resolve/e87f176479d0855a907a41277aca2f8ee7a09523/mmproj-F16.gguf \
    /opt/justina/models/llm/Qwen3.5-4B-mmproj-F16.gguf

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
