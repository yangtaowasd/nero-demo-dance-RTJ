#!/usr/bin/env python3
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray

from neroarm_control.agx_nero import Nero, unwrap_sdk_value
from neroarm_control.constants import (
    HOME_JOINTS_RAD,
    IDENTITY_DIRECTION_MATRIX,
    JOINT_NAMES,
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


class NeroArmDriver(Node):
    def __init__(self):
        super().__init__("neroarm_driver")

        self.declare_parameter("command_topic", "/neroarm/command_joints")
        self.declare_parameter("status_topic", "/neroarm/status_joints")
        self.declare_parameter("joint_state_topic", "/left/joint_states")
        self.declare_parameter("side", "left")
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("execute_motion", False)
        self.declare_parameter("connect_on_start", True)
        self.declare_parameter("auto_enable", True)
        self.declare_parameter("speed_percent", 30)
        self.declare_parameter("read_rate", 50.0)
        self.declare_parameter("max_command_delta", 0.25)
        self.declare_parameter("home_on_shutdown", True)
        self.declare_parameter("shutdown_home_timeout", 4.0)
        self.declare_parameter("shutdown_home_tolerance", 0.03)
        self.declare_parameter("joint_direction_matrix", str(IDENTITY_DIRECTION_MATRIX))
        self.declare_parameter("joint_zero_offset", "[0,0,0,0,0,0,0]")
        self.declare_parameter("safety_enabled", True)
        self.declare_parameter("base_keepout_radius", 0.18)
        self.declare_parameter("center_keepout_half_x", 0.28)
        self.declare_parameter("center_keepout_half_y", 0.45)
        self.declare_parameter("center_keepout_z_min", 0.50)
        self.declare_parameter("center_keepout_z_max", 1.35)

        self.command_topic = self.get_parameter("command_topic").value
        self.status_topic = self.get_parameter("status_topic").value
        self.joint_state_topic = self.get_parameter("joint_state_topic").value
        self.side = str(self.get_parameter("side").value)
        self.can_interface = self.get_parameter("can_interface").value
        self.execute_motion = read_bool(self, "execute_motion")
        self.connect_on_start = read_bool(self, "connect_on_start")
        self.auto_enable = read_bool(self, "auto_enable")
        self.speed_percent = int(self.get_parameter("speed_percent").value)
        self.read_rate = float(self.get_parameter("read_rate").value)
        self.max_command_delta = float(self.get_parameter("max_command_delta").value)
        self.home_on_shutdown = read_bool(self, "home_on_shutdown")
        self.shutdown_home_timeout = float(self.get_parameter("shutdown_home_timeout").value)
        self.shutdown_home_tolerance = float(self.get_parameter("shutdown_home_tolerance").value)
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

        self.arm = None
        self.arm_ready = False
        self.latest_motor_joints = None

        self.create_subscription(
            Float32MultiArray,
            self.command_topic,
            self.command_callback,
            10,
        )
        self.status_pub = self.create_publisher(Float32MultiArray, self.status_topic, 10)
        self.joint_pub = self.create_publisher(JointState, self.joint_state_topic, 10)
        self.timer = self.create_timer(1.0 / max(self.read_rate, 1.0), self.read_arm)

        if self.connect_on_start:
            self.connect_arm()

        self.get_logger().info(
            f"neroarm_driver started: can={self.can_interface}, command={self.command_topic}, "
            f"execute_motion={self.execute_motion}, home_on_shutdown={self.home_on_shutdown}"
        )

    def connect_arm(self):
        try:
            self.arm = Nero(channel=self.can_interface)
            self.arm.connect()
            self.arm.set_speed_percent(self.speed_percent)
            if self.auto_enable:
                self.arm.enable()
            self.arm_ready = True
            self.get_logger().info("Nero arm connected")
        except Exception as exc:
            self.arm_ready = False
            self.get_logger().error(f"Nero arm connect failed: {exc}")

    def command_callback(self, msg):
        if len(msg.data) != 7:
            self.get_logger().warning(f"command length must be 7, got {len(msg.data)}")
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

        if not self.execute_motion:
            self.get_logger().warning(
                f"execute_motion=false, dry-run motor target: {motor_target.round(4).tolist()}",
                throttle_duration_sec=1.0,
            )
            return

        if not self.arm_ready:
            self.get_logger().warning("arm is not ready, skip move_j", throttle_duration_sec=1.0)
            return

        if self.latest_motor_joints is None:
            self.get_logger().warning(
                "current joint status is not ready, skip move_j",
                throttle_duration_sec=1.0,
            )
            return

        max_delta = float(np.max(np.abs(motor_target - self.latest_motor_joints)))
        if max_delta > self.max_command_delta:
            motor_target = limit_step(
                self.latest_motor_joints,
                motor_target,
                self.max_command_delta,
            )
            safe, reason = self.safety.validate(motor_target)
            if not safe:
                self.get_logger().warning(
                    f"limited target rejected: {reason}",
                    throttle_duration_sec=0.5,
                )
                return
            self.get_logger().warning(
                f"command jump limited: max_delta={max_delta:.3f}, "
                f"step_limit={self.max_command_delta:.3f}, "
                f"limited_target={motor_target.round(4).tolist()}",
                throttle_duration_sec=1.0,
            )

        try:
            self.arm.move_j(motor_target.astype(float).tolist())
            self.get_logger().info(f"move_j motor target: {motor_target.round(4).tolist()}")
        except Exception as exc:
            self.get_logger().error(f"move_j failed: {exc}")

    def read_arm(self):
        if not self.arm_ready:
            return

        try:
            motor_joints = self.read_motor_joints_once()
            if motor_joints is None:
                return

            self.latest_motor_joints = motor_joints
            logical_joints = self.mapper.motor_to_logical(motor_joints)

            status_msg = Float32MultiArray()
            status_msg.data = logical_joints.astype(float).tolist()
            self.status_pub.publish(status_msg)

            joint_msg = JointState()
            joint_msg.header.stamp = self.get_clock().now().to_msg()
            hand_joint_names = revo2_joint_names(self.side)
            joint_msg.name = JOINT_NAMES + hand_joint_names
            joint_msg.position = (
                motor_joints.astype(float).tolist()
                + [0.0] * len(hand_joint_names)
            )
            self.joint_pub.publish(joint_msg)

        except Exception as exc:
            self.get_logger().error(f"read joint failed: {exc}", throttle_duration_sec=1.0)

    def read_motor_joints_once(self):
        joint_angles = unwrap_sdk_value(self.arm.get_joint_angles())
        if joint_angles is None:
            self.get_logger().warning("joint_angles is None", throttle_duration_sec=1.0)
            return None

        motor_joints = np.asarray(list(joint_angles), dtype=float)
        if motor_joints.size != 7:
            self.get_logger().warning(
                f"joint_angles length must be 7, got {motor_joints.size}",
                throttle_duration_sec=1.0,
            )
            return None
        self.latest_motor_joints = motor_joints
        return motor_joints

    def move_home_before_shutdown(self):
        if not self.home_on_shutdown or not self.execute_motion:
            return

        motor_home = self.mapper.logical_to_motor(HOME_JOINTS_RAD)
        safe, reason = self.safety.validate(motor_home)
        if not safe:
            self.get_logger().warning(f"shutdown home rejected: {reason}")
            return

        current = self.read_motor_joints_once()
        if current is None:
            self.get_logger().warning("shutdown home skipped: current joint status is not ready")
            return

        self.get_logger().info(
            "shutdown: moving to logical home [0, 90, 0, 0, 0, 0, 0] before disable"
        )
        deadline = time.monotonic() + max(self.shutdown_home_timeout, 0.1)
        period = 0.10

        while time.monotonic() < deadline:
            current = self.read_motor_joints_once()
            if current is None:
                current = self.latest_motor_joints
            if current is None:
                break

            max_delta = float(np.max(np.abs(motor_home - current)))
            if max_delta <= self.shutdown_home_tolerance:
                break

            target = limit_step(current, motor_home, self.max_command_delta)
            safe, reason = self.safety.validate(target)
            if not safe:
                self.get_logger().warning(f"shutdown limited home rejected: {reason}")
                return

            self.arm.move_j(target.astype(float).tolist())
            time.sleep(period)

        current = self.read_motor_joints_once()
        if current is None:
            current = self.latest_motor_joints
        if current is not None:
            max_delta = float(np.max(np.abs(motor_home - current)))
            if max_delta <= self.shutdown_home_tolerance:
                self.arm.move_j(motor_home.astype(float).tolist())
            else:
                self.get_logger().warning(
                    f"shutdown home timeout before final target: remaining_delta={max_delta:.3f}"
                )
        time.sleep(0.3)

    def destroy_node(self):
        if self.arm_ready and self.arm is not None:
            try:
                self.move_home_before_shutdown()
                self.arm.disable()
                self.arm.disconnect()
            except Exception as exc:
                self.get_logger().warning(f"arm shutdown failed: {exc}")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NeroArmDriver()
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
