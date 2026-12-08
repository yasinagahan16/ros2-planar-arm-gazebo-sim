FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    ros-humble-gz-ros2-control \
    ros-humble-ros-gz \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-rviz2 \
    ros-humble-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY . /app

RUN sed -i 's/\r$//' /app/arm_controller.py \
    && bash -lc "source /opt/ros/humble/setup.bash && colcon build --symlink-install"

CMD ["bash", "-lc", "source /opt/ros/humble/setup.bash && source /app/install/setup.bash && exec ros2 launch ros2_arm_impedance_sim arm_visualization.launch.py"]
