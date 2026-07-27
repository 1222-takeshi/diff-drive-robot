FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y \
    python3-serial \
    python3-colcon-common-extensions \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 \
    socat \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y git \
    && cd /ros2_ws/src \
    && git clone --depth 1 https://github.com/YDLIDAR/ydlidar_ros2_driver.git \
    && apt-get purge -y git && apt-get autoremove -y \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY ros2_ws/src/ src/

RUN if [ -d src/ddr_base_driver ]; then \
      . /opt/ros/jazzy/setup.sh && colcon build --symlink-install; \
    fi

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
