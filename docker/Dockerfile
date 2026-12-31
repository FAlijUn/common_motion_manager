FROM ghcr.io/astral-sh/uv:0.13.13 AS uv
FROM osrf/ros:humble-desktop

ARG UBUNTU_MIRROR
ARG ROS_MIRROR
ARG CUDA_HOST=developer.download.nvidia.com
# MoveIt core/planning and ros2_control interfaces/controllers build from source.
# Studio uses SDL2/X11 and Filament with Vulkan.
# The CUDA packages below target Ubuntu 22.04 / amd64.
RUN if [ -n "$UBUNTU_MIRROR" ]; then \
      sed -Ei "s#http://(archive|security)[.]ubuntu[.]com/ubuntu#$UBUNTU_MIRROR#g" /etc/apt/sources.list; \
    fi \
    && if [ -n "$ROS_MIRROR" ]; then \
      sed -i -e 's/^Types:.*/Types: deb/' -e "s|http://packages.ros.org/ros2/ubuntu|$ROS_MIRROR|g" /etc/apt/sources.list.d/ros2.sources; \
    fi \
    && curl -fsSL --retry 3 -o /tmp/cuda-keyring.deb \
      "https://$CUDA_HOST/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb" \
    && dpkg -i /tmp/cuda-keyring.deb && rm /tmp/cuda-keyring.deb \
    && sed -i "s/developer.download.nvidia.com/$CUDA_HOST/g" /etc/apt/sources.list.d/cuda-ubuntu2204-x86_64.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      libccd-dev libompl-dev libfcl-dev libzmq5 nlohmann-json3-dev qt6-base-dev \
      libwebp-dev libvulkan1 mesa-vulkan-drivers libx11-dev libxext-dev \
      libxrandr-dev libxcursor-dev libxi-dev libxfixes-dev libxss-dev \
      ros-humble-control-toolbox ros-humble-geometric-shapes ros-humble-moveit-msgs \
      ros-humble-random-numbers ros-humble-ruckig ros-humble-srdfdom \
      cuda-nvcc-13-2 cuda-driver-dev-13-2 cuda-nvrtc-dev-13-2 cuda-cccl-13-2 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=uv /uv /usr/local/bin/uv
ENV CUDA_HOME=/usr/local/cuda \
    PATH=/usr/local/cuda/bin:${PATH} \
    UV_PYTHON_INSTALL_DIR=/opt/uv/python \
    CUROBO_WARP_PYTHON=/opt/warp-venv/bin/python \
    CUROBO_WARP_LIBRARY=/opt/curobo-warp/warp/bin/warp.so
RUN uv python install 3.11 \
    && uv venv --managed-python --python 3.11 /opt/warp-venv \
    && uv pip install --no-cache --python "$CUROBO_WARP_PYTHON" 'warp-lang==1.19.0' \
    && ln -s /opt/warp-venv/lib/python3.11/site-packages /opt/curobo-warp \
    && "$CUROBO_WARP_PYTHON" -c 'import warp; assert warp.__version__ == "1.19.0"' \
    && test -f "$CUROBO_WARP_LIBRARY" && test -f /opt/curobo-warp/warp/native/builtin.h

# Keep the SDK and Studio application sources on the same release.
RUN curl -fsSL --retry 3 -o /tmp/mujoco.tar.gz \
      https://github.com/google-deepmind/mujoco/releases/download/4.2.0/mujoco-4.2.0-linux-x86_64.tar.gz \
    && echo "dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152  /tmp/mujoco.tar.gz" | sha256sum -c - \
    && mkdir -p /opt/mujoco \
    && tar -xzf /tmp/mujoco.tar.gz -C /opt/mujoco --strip-components=1 \
    && rm /tmp/mujoco.tar.gz

COPY studio/ /tmp/studio/
RUN cmake -S /tmp/studio -B /tmp/studio/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/mujoco \
    && cmake --build /tmp/studio/build --target mujoco_studio --parallel 4 \
    && cmake --install /tmp/studio/build \
    && rm -rf /tmp/studio

WORKDIR /workspace
CMD ["bash"]
