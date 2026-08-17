#!/usr/bin/env python3
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray

from neroarm_control.constants import (
    HOME_JOINTS_RAD,
    IDENTITY_DIRECTION_MATRIX,
    JOINT_NAMES,
    JOINT_SPEED_LIMITS_RAD_S,
    revo2_joint_names,
)
from neroarm_control.joint_math import (
    JointMapper,
    clamp_joints,
    limit_step,
    read_bool,
    read_direction_matrix,
    read_vector,
)
from neroarm_control.safety import KeepoutSafety


class NeroArmSim(Node):
    def __init__(self):
        super().__init__("neroarm_sim")

        self.declare_parameter("side", "left")
        self.declare_parameter("command_topic", "/neroarm/command_joints")
        self.declare_parameter("joint_state_topic", "/left/joint_states")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("joint_direction_matrix", str(IDENTITY_DIRECTION_MATRIX))
        self.declare_parameter("joint_zero_offset", "[0,0,0,0,0,0,0]")
        self.declare_parameter("home_joints", HOME_JOINTS_RAD.tolist())
        self.declare_parameter("safety_enabled", True)
        self.declare_parameter("base_keepout_radius", 0.18)
        self.declare_parameter("center_keepout_half_x", 0.28)
        self.declare_parameter("center_keepout_half_y", 0.45)
        self.declare_parameter("center_keepout_z_min", 0.50)
        self.declare_parameter("center_keepout_z_max", 1.35)

        self.side = str(self.get_parameter("side").value)
        self.command_topic = self.get_parameter("command_topic").value
        self.joint_state_topic = self.get_parameter("joint_state_topic").value
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.mapper = JointMapper(
            read_direction_matrix(self, "joint_direction_matrix"),
            read_vector(self, "joint_zero_offset", 7),
        )
        self.safety = KeepoutSafety(
            self.side,
            enabled=read_bool(self, "safety_enabled"),
            base_radius=float(self.get_parameter("base_keepout_radius").value),
            center_half_x=float(self.get_parameter("center_keepout_half_x").value),
            center_half_y=float(self.get_parameter("center_keepout_half_y").value),
            center_z_min=float(self.get_parameter("center_keepout_z_min").value),
            center_z_max=float(self.get_parameter("center_keepout_z_max").value),
        )

        home = read_vector(self, "home_joints", 7)
        self.current_motor_joints = self.mapper.logical_to_motor(home)
        self.target_motor_joints = self.current_motor_joints.copy()
        self.last_time = time.monotonic()

        self.create_subscription(
            Float32MultiArray,
            self.command_topic,
            self.command_callback,
            10,
        )
        self.joint_pub = self.create_publisher(JointState, self.joint_state_topic, 10)
        self.timer = self.create_timer(1.0 / max(self.publish_rate, 1.0), self.publish_state)

        self.get_logger().info(
            f"neroarm_sim started: side={self.side}, command={self.command_topic}, "
            f"joint_states={self.joint_state_topic}"
        )

    def command_callback(self, msg):
        if len(msg.data) != 7:
            self.get_logger().warning(
                f"command length must be 7, got {len(msg.data)}",
                throttle_duration_sec=1.0,
            )
            return

        logical_target = clamp_joints(np.asarray(msg.data, dtype=float))
        motor_target = self.mapper.logical_to_motor(logical_target)
        safe, reason = self.safety.validate(motor_target)
        if not safe:
            self.get_logger().warning(
                f"unsafe target rejected: {reason}",
                throttle_duration_sec=0.5,
            )
            return

        self.target_motor_joints = motor_target

    def publish_state(self):
        now = time.monotonic()
        dt = max(now - self.last_time, 1e-3)
        self.last_time = now
        max_delta = JOINT_SPEED_LIMITS_RAD_S * dt
        self.current_motor_joints = limit_step(
            self.current_motor_joints,
            self.target_motor_joints,
            max_delta,
        )

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        hand_joint_names = revo2_joint_names(self.side)
        msg.name = JOINT_NAMES + hand_joint_names
        msg.position = (
            self.current_motor_joints.astype(float).tolist()
            + [0.0] * len(hand_joint_names)
        )
        self.joint_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NeroArmSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
