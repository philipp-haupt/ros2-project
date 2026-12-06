FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive

WORKDIR /workspace
COPY ros2_ws/src/ /workspace/src/

RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install"

CMD ["/bin/bash", "-lc", "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 run task_planning planning_node"]
