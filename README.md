# ROS 2 2-DOF Arm: RViz and Gazebo

A ROS 2 Humble prototype for a planar two-link arm. It includes a lightweight
RViz-only mode and a Gazebo Fortress physics mode; neither mode requires a
physical robot.

## What is simulated

The arm has link lengths `l1 = 0.5 m` and `l2 = 0.4 m`, revolute joints
`joint1` and `joint2`, and joint limits of `[-pi, pi]`.

The default RViz launch integrates a simple damped joint response in the Python
node and publishes the resulting joint states. It is useful for testing inverse
kinematics and visualization, but does not calculate rigid-body physics.

The Gazebo launch uses a rigid-body simulation with link masses, inertias,
collision geometry, gravity, and a fixed base. In Gazebo mode the Python node
reads the simulated joint states and sends clamped PD effort commands through
`ros2_control`; Gazebo advances the actual simulated joint motion.

## ROS 2 topics

| Topic | Type | Direction | Description |
| --- | --- | --- | --- |
| `/arm/target_xy` | `std_msgs/msg/Float64MultiArray` | Subscribe | `[x, y]` end-effector target in meters |
| `/joint_states` | `sensor_msgs/msg/JointState` | Publish | Joint state from the active mode |
| `/arm/joint_states` | `std_msgs/msg/Float64MultiArray` | Publish | `[q1, q2]` joint positions in radians |
| `/arm/target_marker` | `visualization_msgs/msg/Marker` | Publish | Reachable target position for RViz |
| `/arm_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | Publish in Gazebo mode | Clamped joint effort commands |
| `/clock` | `rosgraph_msgs/msg/Clock` | Bridge in Gazebo mode | Gazebo simulation clock |

Targets must contain exactly two finite values. Unreachable Cartesian targets
are clamped to the arm's reachable annulus. In Gazebo mode, effort commands are
also limited to the joint effort bounds.

## Run locally

Install ROS 2 Humble, Gazebo Fortress, `gz_ros2_control`, `xacro`, and the ROS
2 controllers on Ubuntu. Then build and launch either mode:

```bash
source /opt/ros/humble/setup.bash
cd ros2-arm-impedance-sim
colcon build --symlink-install
source install/setup.bash
```

RViz-only mode:

```bash
ros2 launch ros2_arm_impedance_sim arm_visualization.launch.py
```

Gazebo physics mode:

```bash
ros2 launch ros2_arm_impedance_sim arm_gazebo.launch.py
```

Send a target from another ROS 2 terminal:

```bash
ros2 topic pub --once /arm/target_xy std_msgs/msg/Float64MultiArray "{data: [0.6, 0.2]}"
```

## Docker

Build the image from the project directory:

```bash
docker build -t ros2-arm-impedance-sim .
```

The image includes Gazebo Fortress, `gz_ros2_control`, RViz, and the ROS
controllers. On Linux, run Gazebo mode with an X11 display:

```bash
docker run -it --name arm-gazebo \
  -e DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  ros2-arm-impedance-sim \
  bash -lc "source /opt/ros/humble/setup.bash && source /app/install/setup.bash && ros2 launch ros2_arm_impedance_sim arm_gazebo.launch.py"
```

### Windows 11 with WSLg

Enable Docker Desktop WSL integration for the Ubuntu distribution. From that
Ubuntu WSL terminal, build the image from the Windows project folder and launch
the Gazebo physics mode:

```bash
cd "/mnt/c/Users/<your-user>/OneDrive/Masaüstü/ros2-arm-impedance-sim"
docker build -t ros2-arm-impedance-sim .
docker run -it --name arm-gazebo \
  -e DISPLAY -e WAYLAND_DISPLAY -e XDG_RUNTIME_DIR \
  -v /mnt/wslg:/mnt/wslg \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  ros2-arm-impedance-sim \
  bash -lc "source /opt/ros/humble/setup.bash && source /app/install/setup.bash && ros2 launch ros2_arm_impedance_sim arm_gazebo.launch.py"
```

Gazebo and RViz open from the container. In another Ubuntu WSL terminal, send
a target:

```bash
docker exec arm-gazebo bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic pub --once /arm/target_xy std_msgs/msg/Float64MultiArray "{data: [0.6, 0.2]}"'
```

This is a software simulation, not a hardware safety certification. Dynamics
and controller gains are prototype values and may need tuning for a real robot.

## License

This project is licensed under the Apache-2.0 License. See [LICENSE](LICENSE).
