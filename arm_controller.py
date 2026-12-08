#!/usr/bin/env python3
"""ROS 2 impedance-style controller for a planar 2-DOF arm."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker


class ArmImpedanceController(Node):
    """Track Cartesian targets using analytical IK and damped joint control."""

    def __init__(self) -> None:
        super().__init__("arm_impedance_controller")

        self.l1 = 0.5
        self.l2 = 0.4
        self.dt = 0.02
        self.kp = 12.0
        self.kd = 4.0
        self.max_effort = 8.0
        self.q_min = (-math.pi, -math.pi)
        self.q_max = (math.pi, math.pi)
        self.gazebo_mode = bool(self.declare_parameter("gazebo_mode", False).value)

        self.q = [0.0, 0.0]
        self.qd = [0.0, 0.0]
        self.target_q = [0.0, 0.0]
        self._has_joint_state = False

        self.target_sub = self.create_subscription(
            Float64MultiArray, "/arm/target_xy", self._target_callback, 10
        )
        self.joint_pub = self.create_publisher(
            Float64MultiArray, "/arm/joint_states", 10
        )
        self.target_marker_pub = self.create_publisher(
            Marker, "/arm/target_marker", 10
        )
        if self.gazebo_mode:
            self.joint_state_sub = self.create_subscription(
                JointState, "/joint_states", self._joint_state_callback, 10
            )
            self.effort_pub = self.create_publisher(
                Float64MultiArray, "/arm_effort_controller/commands", 10
            )
        else:
            self.ros_joint_pub = self.create_publisher(
                JointState, "/joint_states", 10
            )
        self.timer = self.create_timer(self.dt, self._control_step)

        if self.gazebo_mode:
            self.get_logger().info(
                "Arm impedance controller ready in Gazebo effort-control mode."
            )
        else:
            self.get_logger().info(
                "Arm impedance controller ready; initial end-effector target is (0.9, 0.0)."
            )

    def _target_callback(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != 2 or not all(math.isfinite(value) for value in msg.data):
            self.get_logger().warning(
                "Ignoring target: /arm/target_xy must contain exactly two finite values."
            )
            return

        self.target_q = self._inverse_kinematics(msg.data[0], msg.data[1])

    def _joint_state_callback(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        velocities = dict(zip(msg.name, msg.velocity))
        joint_names = ("joint1", "joint2")

        if not all(name in positions for name in joint_names):
            return

        joint_positions = [positions[name] for name in joint_names]
        if not all(math.isfinite(value) for value in joint_positions):
            return

        self.q = joint_positions
        self.qd = [
            velocities.get(name, 0.0)
            if math.isfinite(velocities.get(name, 0.0))
            else 0.0
            for name in joint_names
        ]
        self._has_joint_state = True

    def _inverse_kinematics(self, x: float, y: float) -> list[float]:
        """Return the elbow-down IK solution, clamping to reachable radii."""
        radius = math.hypot(x, y)
        min_reach = abs(self.l1 - self.l2)
        max_reach = self.l1 + self.l2
        clamped_radius = min(max(radius, min_reach), max_reach)

        if radius > 0.0:
            scale = clamped_radius / radius
            x *= scale
            y *= scale
        else:
            # At the origin, choose a deterministic direction for the minimum reach.
            x, y = min_reach, 0.0

        cos_q2 = (
            x * x + y * y - self.l1 * self.l1 - self.l2 * self.l2
        ) / (2.0 * self.l1 * self.l2)
        cos_q2 = min(1.0, max(-1.0, cos_q2))
        q2 = math.acos(cos_q2)
        q1 = math.atan2(y, x) - math.atan2(
            self.l2 * math.sin(q2), self.l1 + self.l2 * math.cos(q2)
        )

        return [
            min(max(q1, self.q_min[0]), self.q_max[0]),
            min(max(q2, self.q_min[1]), self.q_max[1]),
        ]

    def _control_step(self) -> None:
        if self.gazebo_mode:
            if not self._has_joint_state:
                return

            effort = [
                min(
                    max(
                        self.kp * (self.target_q[index] - self.q[index])
                        - self.kd * self.qd[index],
                        -self.max_effort,
                    ),
                    self.max_effort,
                )
                for index in range(2)
            ]
            effort_msg = Float64MultiArray()
            effort_msg.data = effort
            self.effort_pub.publish(effort_msg)
        else:
            for index in range(2):
                error = self.target_q[index] - self.q[index]
                acceleration = self.kp * error - self.kd * self.qd[index]
                self.qd[index] += acceleration * self.dt
                next_q = self.q[index] + self.qd[index] * self.dt
                limited_q = min(max(next_q, self.q_min[index]), self.q_max[index])

                if limited_q != next_q:
                    self.qd[index] = 0.0
                self.q[index] = limited_q

            joint_state = JointState()
            joint_state.header.stamp = self.get_clock().now().to_msg()
            joint_state.name = ["joint1", "joint2"]
            joint_state.position = self.q.copy()
            joint_state.velocity = self.qd.copy()
            joint_state.effort = [0.0, 0.0]
            self.ros_joint_pub.publish(joint_state)

        msg = Float64MultiArray()
        msg.data = self.q.copy()
        self.joint_pub.publish(msg)

        target_marker = Marker()
        target_marker.header.stamp = self.get_clock().now().to_msg()
        target_marker.header.frame_id = "base_link"
        target_marker.ns = "arm_target"
        target_marker.id = 0
        target_marker.type = Marker.SPHERE
        target_marker.action = Marker.ADD
        target_marker.pose.position.x = (
            self.l1 * math.cos(self.target_q[0])
            + self.l2 * math.cos(self.target_q[0] + self.target_q[1])
        )
        target_marker.pose.position.y = (
            self.l1 * math.sin(self.target_q[0])
            + self.l2 * math.sin(self.target_q[0] + self.target_q[1])
        )
        target_marker.pose.orientation.w = 1.0
        target_marker.scale.x = 0.08
        target_marker.scale.y = 0.08
        target_marker.scale.z = 0.08
        target_marker.color.r = 1.0
        target_marker.color.g = 0.25
        target_marker.color.b = 0.1
        target_marker.color.a = 1.0
        self.target_marker_pub.publish(target_marker)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ArmImpedanceController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
