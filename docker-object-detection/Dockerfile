FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-numpy \
    python3-opencv \
    python3-pytest \
    ros-humble-cv-bridge \
    ros-humble-message-filters \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY ros2_ws/src/ /workspace/src/

RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install"

CMD ["/bin/bash", "-lc", "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 run object_detection object_detection_node"]
