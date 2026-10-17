FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y \
    python3-serial \
    python3-colcon-common-extensions \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-xacro \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 \
    socat \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws/src

RUN apt-get update && apt-get install -y \
    git \
    cmake \
    build-essential \
    # upstream's default branch doesn't build against ROS 2 Jazzy's rclcpp
    # (declare_parameter single-arg overload was removed); this fork's
    # 'humble' branch already carries the Jazzy-compatible fix.
    && git clone --depth 1 --branch humble --recurse-submodules https://github.com/1222-takeshi/ydlidar_ros2_driver.git \
    && git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git /tmp/YDLidar-SDK \
    && cmake -S /tmp/YDLidar-SDK -B /tmp/YDLidar-SDK/build \
    && cmake --build /tmp/YDLidar-SDK/build -j"$(nproc)" \
    && cmake --install /tmp/YDLidar-SDK/build \
    && ldconfig \
    && rm -rf /tmp/YDLidar-SDK \
    && apt-get purge -y git && apt-get autoremove -y \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY ros2_ws/src/ src/

RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
