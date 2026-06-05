#!/usr/bin/env python3
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from neroarm_control.joint_math import clamp_joints, parameter_as_list


class NeroArmCommand(Node):
    def __init__(self):
        super().__init__("neroarm_command")

        self.declare_parameter("command_topic", "/neroarm/command_joints")
        self.declare_parameter(
            "target_joints_deg",
            descriptor=ParameterDescriptor(dynamic_typing=True),
        )
        self.declare_parameter("publish_rate", 2.0)
        self.declare_parameter("repeat", False)

        self.command_topic = self.get_parameter("command_topic").value
        target_deg = np.asarray(
            parameter_as_list(self.get_parameter("target_joints_deg").value),
            dtype=float,
        )
        if target_deg.size != 7:
            self.get_logger().warning("target_joints_deg must have 7 values; using home")
            target_deg = np.asarray([0.0, 90.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

        self.target = clamp_joints(np.deg2rad(target_deg))
        self.repeat = bool(self.get_parameter("repeat").value)
        self.pub = self.create_publisher(Float32MultiArray, self.command_topic, 10)
        self.timer = self.create_timer(
            1.0 / max(float(self.get_parameter("publish_rate").value), 0.1),
            self.publish_command,
        )
        self.sent = False

    def publish_command(self):
        if self.sent and not self.repeat:
            return
        msg = Float32MultiArray()
        msg.data = self.target.astype(float).tolist()
        self.pub.publish(msg)
        self.sent = True
        self.get_logger().info(
            f"published target deg: {np.rad2deg(self.target).round(2).tolist()}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = NeroArmCommand()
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
