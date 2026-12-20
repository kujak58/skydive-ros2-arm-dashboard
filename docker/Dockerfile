# skydive-b601:jazzy: the B601-DM driver and the Skydive dashboard (rosbridge,
# web_video_server, the web page) on ROS 2 Jazzy (Ubuntu 24.04). Builds on arm64 (Jetson) and x86-64 (WSL, PC).
# Build with scripts/b601.sh <host> build (from the repository root:
# docker build -f docker/Dockerfile -t skydive-b601:jazzy .).
# "debconf: delaying package configuration, since apt-utils is not installed"
# during apt-get is harmless.
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-pytest \
        python3-yaml \
        python3-numpy \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-rosbridge-suite \
        ros-jazzy-v4l2-camera \
        ros-jazzy-web-video-server \
    && rm -rf /var/lib/apt/lists/*

# motorbridge (Damiao motors; wheels for x86-64 and aarch64) in a venv whose
# site-packages goes on PYTHONPATH, so every node sees it whatever its shebang.
COPY --from=ghcr.io/astral-sh/uv:latest /uv /usr/local/bin/uv
RUN uv venv /opt/venv --python /usr/bin/python3 --system-site-packages \
    && uv pip install --python /opt/venv/bin/python "motorbridge>=0.6.1,<0.7" \
        "python-fcl>=0.7,<0.8"
ENV PYTHONPATH=/opt/venv/lib/python3.12/site-packages

# Seeed's arm URDF (reBotArmController_ROS2; the meshes are not needed). Their package.xml
# declares Apache-2.0 but the repository has no LICENSE file, so they are not in this
# repository: scripts/b601.sh fetches them into third_party/seeed (git-ignored) on the
# machine it runs on, before the build (see the README's License).
# Fetched there and not here: the robot's network may not reach GitHub.
COPY third_party/seeed /opt/seeed
ENV SKYDIVE_URDF=/opt/seeed/src/rebotarm_bringup/description/DM/urdf/ReBot_Arm_DM.urdf

# This repository: the Python core straight from the source (entrypoint puts it
# on PYTHONPATH), the ROS packages built with colcon.
WORKDIR /ws
# The messages first, in a layer of their own: the only package compiled (C,
# C++ and the DDS type support, minutes on a Jetson), rebuilt only when they change
COPY ros2/skydive_b601_interfaces /ws/src/skydive_b601_demo/ros2/skydive_b601_interfaces
RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --base-paths src/skydive_b601_demo/ros2 --event-handlers console_direct- \
        --packages-select skydive_b601_interfaces \
    && rm -rf build log
COPY . /ws/src/skydive_b601_demo
RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --base-paths src/skydive_b601_demo/ros2 --event-handlers console_direct- \
        --packages-skip skydive_b601_interfaces \
    && rm -rf build log
ENV SKYDIVE_ARM_CONFIG=/ws/src/skydive_b601_demo/config/b601_dm.yaml
# The last serial port connected (b601.sh mounts a volume here)
ENV SKYDIVE_PORT_FILE=/var/lib/skydive/port
ENV SKYDIVE_OFFSETS_FILE=/var/lib/skydive/offsets.json
# The USB cameras chosen in the dashboard
ENV SKYDIVE_CAMERA_FILE=/var/lib/skydive/cameras.json

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
