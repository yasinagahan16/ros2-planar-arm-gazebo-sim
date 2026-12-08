from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("ros2_arm_impedance_sim"))
    gazebo_share = Path(get_package_share_directory("ros_gz_sim"))
    robot_description = xacro.process_file(
        str(package_share / "urdf" / "planar_arm.urdf.xacro")
    ).toxml()
    world = package_share / "worlds" / "arm_world.sdf"
    gazebo_launch = gazebo_share / "launch" / "gz_sim.launch.py"
    gz_args = LaunchConfiguration("gz_args")
    start_rviz = LaunchConfiguration("start_rviz")

    start_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_launch)),
        launch_arguments={"gz_args": gz_args}.items(),
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": True},
        ],
    )
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "planar_arm",
            "-allow_renaming",
            "true",
        ],
    )
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
        output="screen",
    )
    effort_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_effort_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
        output="screen",
    )
    impedance_controller = Node(
        package="ros2_arm_impedance_sim",
        executable="arm_controller",
        name="arm_impedance_controller",
        output="screen",
        parameters=[{"gazebo_mode": True, "use_sim_time": True}],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", str(package_share / "rviz" / "arm.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gz_args",
                default_value=f"-r -v 1 {world}",
                description="Arguments passed to the Gazebo Sim process.",
            ),
            DeclareLaunchArgument(
                "start_rviz",
                default_value="true",
                description="Whether to launch RViz alongside Gazebo.",
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_robot,
                    on_exit=[joint_state_broadcaster],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=[effort_controller],
                )
            ),
            start_gazebo,
            robot_state_publisher,
            clock_bridge,
            spawn_robot,
            impedance_controller,
            rviz,
        ]
    )
