from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("ros2_arm_impedance_sim"))
    robot_description = xacro.process_file(
        str(package_share / "urdf" / "planar_arm.urdf.xacro")
    ).toxml()
    rviz_config = str(package_share / "rviz" / "arm.rviz")

    return LaunchDescription(
        [
            Node(
                package="ros2_arm_impedance_sim",
                executable="arm_controller",
                name="arm_impedance_controller",
                output="screen",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
            ),
        ]
    )
