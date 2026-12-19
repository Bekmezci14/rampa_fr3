# RAMPA - Franka Research 3 simulation environment (ROS 2 Jazzy).
#
# Browser desktop (noVNC) + franka_ros2 (jazzy) + ros_tcp_endpoint (main-ros2).
# For the FAKE robot only: the arm controller is switched to the position
# interface. Do not use this image with the real robot (it also has no
# real-time kernel); use a native Ubuntu 24.04 + PREEMPT_RT PC for that.
FROM tiryoh/ros2-desktop-vnc:jazzy

ENV ROS_DISTRO=jazzy
ARG FRANKA_ROS2_BRANCH=jazzy
ARG TCP_ENDPOINT_BRANCH=main-ros2

RUN apt-get update && apt-get install -y --no-install-recommends \
        git python3-vcstool python3-rosdep python3-colcon-common-extensions \
        build-essential cmake python3-numpy \
        ros-jazzy-moveit \
    && rm -rf /var/lib/apt/lists/*

# Underlay: franka_ros2 + its pinned dependencies (libfranka, franka_description, ...)
# and the Unity TCP bridge.
WORKDIR /opt/franka_ws
RUN git clone --depth 1 -b ${FRANKA_ROS2_BRANCH} https://github.com/frankarobotics/franka_ros2.git src \
    && vcs import src < src/dependency.repos --recursive --skip-existing \
    && git clone --depth 1 -b ${TCP_ENDPOINT_BRANCH} https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git src/ros_tcp_endpoint

RUN apt-get update \
    && (rosdep init 2>/dev/null || true) \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y --skip-keys=zed_wrapper \
    && rm -rf /var/lib/apt/lists/*

# Fake hardware has no effort interface that moves the arm: use position.
# Fails the build if the file layout changed, instead of silently doing nothing.
RUN f=src/franka_fr3_moveit_config/config/fr3_ros_controllers.yaml \
    && grep -q -- '- effort' "$f" \
    && sed -i 's/^\(\s*\)- effort$/\1- position/' "$f" \
    && ! grep -q -- '- effort' "$f"

RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF \
    && rm -rf build log

# Every new terminal: underlay + the RAMPA overlay (if it was built).
RUN echo 'source /opt/franka_ws/install/setup.bash' >> /home/ubuntu/.bashrc \
    && echo '[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash' >> /home/ubuntu/.bashrc

WORKDIR /home/ubuntu/ros2_ws
