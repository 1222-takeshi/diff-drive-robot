FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y \
    python3-serial \
    python3-colcon-common-extensions \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    socat \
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
