FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake python3-colcon-common-extensions \
    libpcl-dev libyaml-cpp-dev libssl-dev libeigen3-dev libgtest-dev qtbase5-dev \
    python3-numpy python3-scipy python3-yaml python3-pytest \
    ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
    ros-humble-controller-manager ros-humble-effort-controllers \
    ros-humble-joint-state-broadcaster ros-humble-xacro \
    ros-humble-robot-state-publisher ros-humble-rviz2 \
    ros-humble-tf2-geometry-msgs ros-humble-sensor-msgs-py \
    ros-humble-ament-cmake-gtest fonts-noto-cjk \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
CMD ["sleep", "infinity"]
