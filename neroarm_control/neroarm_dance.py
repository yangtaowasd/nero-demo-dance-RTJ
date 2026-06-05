#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32

from neroarm_control.constants import HOME_JOINTS_RAD, JOINT_LIMITS_RAD


def lerp(a, b, alpha):
    return (1.0 - alpha) * a + alpha * b


def smoothstep(x):
    x = float(np.clip(x, 0.0, 1.0))
    return x * x * (3.0 - 2.0 * x)


GROUP_1_KEYFRAMES = [
    ("ready", 0.7, [0, 90, 0, 0, 0, 0, 0]),
    ("overhead_raise_right", 0.45, [-109, 125, -95, 85, -65, 35, 55]),
    ("overhead_hold", 0.45, [-109, 125, -95, 85, -70, 35, 55]),
    ("overhead_snap", 0.45, [-109, 125, -95, 85, -70, 35, 55]),
    ("reverse_sweep", 0.55, [-70, 108, 84, 64, -90, 35, 55]),
    ("front_cut", 0.55, [72, 72, -84, 92, 90, -28, -55]),
    ("low_uchi", 0.45, [20, 90, -118, -12, 85, -30, -45]),
    ("high_snap", 0.45, [35, 55, 135, 122, -75, 35, 45]),
    ("finish_left", 0.6, [-58, 95, -28, 35, 95, 16, -55]),
    ("finish_right", 0.6, [58, 96, 28, 76, -95, -16, 55]),
    ("ready_reset", 0.7, [0, 90, 0, 0, 0, 0, 0]),
]

GROUP_2_KEYFRAMES = [
    ("wota_ready", 0.7, [0, 90, 0, 0, 0, 0, 0]),
    ("romance_up_right", 0.45, [-109, 125, -95, 85, -65, 35, 55]),
    ("romance_hold", 0.45, [-109, 125, -95, 85, -70, 35, 55]),
    ("romance_snap", 0.45, [-109, 125, -95, 85, -70, 35, 55]),
    ("reverse_blade", 0.55, [-70, 108, 84, 64, -90, 35, 55]),
    ("front_thrust", 0.55, [72, 72, -84, 92, 90, -28, -55]),
    ("low_scoop", 0.45, [20, 52, -118, -12, 85, -30, -45]),
    ("high_snap", 0.45, [35, 55, 135, 122, -75, 35, 45]),
    ("thunder_left", 0.6, [-58, 95, -28, 35, 95, 16, -55]),
    ("thunder_right", 0.6, [58, 96, 28, 76, -95, -16, 55]),
    ("wota_reset", 0.7, [0, 90, 0, 0, 0, 0, 0]),
]

GROUP_3_KEYFRAMES = [
    ("mechanical_ready", 0.7, [0, 90, 0, 5, 0, 0, 0]),
    ("outside_bow", 0.55, [0, 96, 0, 32, 18, 6, 8]),
    ("outside_fold_left", 0.55, [58, 98, 62, 30, 24, 10, -10]),
    ("outside_orbit_left", 0.55, [88, 92, 42, 12, 28, 8, 14]),
    ("outside_orbit_right", 0.55, [-88, 92, -42, 12, -28, -8, -14]),
    ("outside_fold_right", 0.55, [-58, 98, -62, 30, -24, -10, 10]),
    ("outside_peek", 0.55, [0, 104, 55, 54, 20, 8, 12]),
    ("outside_close", 0.55, [0, 96, -55, 12, 18, -8, -12]),
    ("mechanical_reset", 0.7, [0, 90, 0, 0, 0, 0, 0]),
]

GROUP_4_KEYFRAMES = [
    ("negative_ready", 0.7, [0, 90, 0, 0, 0, 0, 0]),
    ("under_scoop_center", 0.55, [0, 34, 0, -20, 12, 6, 8]),
    ("under_scoop_left", 0.55, [70, 32, -55, -26, 22, 8, -10]),
    ("floor_wave_left", 0.55, [105, 30, 35, -42, 26, 10, 12]),
    ("under_scoop_right", 0.55, [-70, 32, 55, -26, -22, -8, 10]),
    ("floor_wave_right", 0.55, [-105, 30, -35, -42, -26, -10, -12]),
    ("negative_cross", 0.55, [0, 36, 95, -35, 20, 6, 14]),
    ("lift_from_under", 0.6, [0, 58, -95, 50, -18, -8, -14]),
    ("negative_reset", 0.7, [0, 90, 0, 5, 0, 0, 0]),
]

DANCE_GROUPS = {
    0: GROUP_1_KEYFRAMES + GROUP_2_KEYFRAMES + GROUP_3_KEYFRAMES + GROUP_4_KEYFRAMES,
    1: GROUP_1_KEYFRAMES,
    2: GROUP_2_KEYFRAMES,
    3: GROUP_3_KEYFRAMES,
    4: GROUP_4_KEYFRAMES,
}


class DanceTrack:
    def __init__(self, keyframes_deg):
        self.keyframes = []
        for index, keyframe in enumerate(keyframes_deg):
            if len(keyframe) == 2:
                duration, joints = keyframe
                name = f"action_{index + 1:02d}"
            else:
                name, duration, joints = keyframe
            self.keyframes.append((
                str(name),
                float(duration),
                np.deg2rad(np.asarray(joints, dtype=float)),
            ))
        self.total_time = sum(duration for _, duration, _ in self.keyframes)

    def sample(self, t):
        if self.total_time <= 0.0:
            return HOME_JOINTS_RAD.copy(), 0, "idle"

        t = t % self.total_time
        elapsed = 0.0
        for index, (name, duration, start) in enumerate(self.keyframes):
            next_joints = self.keyframes[(index + 1) % len(self.keyframes)][2]
            if elapsed <= t < elapsed + duration:
                phase = (t - elapsed) / max(duration, 1e-6)
                return lerp(start, next_joints, smoothstep(phase)), index + 1, name
            elapsed += duration
        name = self.keyframes[-1][0]
        return self.keyframes[-1][2].copy(), len(self.keyframes), name


class NeroArmDance(Node):
    def __init__(self):
        super().__init__("neroarm_dance")

        self.declare_parameter("left_command_topic", "/left/neroarm/command_joints")
        self.declare_parameter("right_command_topic", "/right/neroarm/command_joints")
        self.declare_parameter("action_id_topic", "/neroarm_dance/action_id")
        self.declare_parameter("group_id_topic", "/neroarm_dance/group_id")
        self.declare_parameter("dance_group", 1)
        self.declare_parameter("publish_rate", 30.0)
        self.declare_parameter("speed_scale", 1.0)
        self.declare_parameter("action_duration", 1.0)
        self.declare_parameter("wrist_scale", 0.65)
        self.declare_parameter("j2_offset_deg", -45.0)
        self.declare_parameter("mirror_right", True)
        self.declare_parameter("loop", True)
        self.declare_parameter("next_group", 0)

        self.left_topic = self.get_parameter("left_command_topic").value
        self.right_topic = self.get_parameter("right_command_topic").value
        self.action_id_topic = self.get_parameter("action_id_topic").value
        self.group_id_topic = self.get_parameter("group_id_topic").value
        self.dance_group = int(self.get_parameter("dance_group").value)
        if self.dance_group not in DANCE_GROUPS:
            self.get_logger().warning(f"dance_group={self.dance_group} is not available; using group 1")
            self.dance_group = 1
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.speed_scale = max(float(self.get_parameter("speed_scale").value), 0.05)
        self.action_duration = float(self.get_parameter("action_duration").value)
        self.wrist_scale = max(float(self.get_parameter("wrist_scale").value), 0.0)
        self.j2_offset_rad = math.radians(float(self.get_parameter("j2_offset_deg").value))
        self.mirror_right = bool(self.get_parameter("mirror_right").value)
        self.loop = bool(self.get_parameter("loop").value)
        self.next_group = int(self.get_parameter("next_group").value)

        self.left_pub = self.create_publisher(Float32MultiArray, self.left_topic, 10)
        self.right_pub = self.create_publisher(Float32MultiArray, self.right_topic, 10)
        self.action_id_pub = self.create_publisher(Int32, self.action_id_topic, 10)
        self.group_id_pub = self.create_publisher(Int32, self.group_id_topic, 10)

        keyframes = DANCE_GROUPS[self.dance_group]
        if self.action_duration > 0.0:
            keyframes = [(name, self.action_duration, joints) for name, _, joints in keyframes]
        self.track = DanceTrack(keyframes)

        self.start_time = self.get_clock().now()
        self.finished = False
        self.last_action_id = None
        self.timer = self.create_timer(1.0 / max(self.publish_rate, 1.0), self.publish_dance)

        self.get_logger().info(
            f"neroarm_dance started: left={self.left_topic}, right={self.right_topic}, "
            f"group={self.dance_group}, group_id_topic={self.group_id_topic}, "
            f"action_id_topic={self.action_id_topic}, actions={len(self.track.keyframes)}, "
            f"speed_scale={self.speed_scale}, action_duration={self.action_duration:.2f}s, "
            f"wrist_scale={self.wrist_scale}, "
            f"j2_offset_deg={math.degrees(self.j2_offset_rad):.1f}, next_group={self.next_group}"
        )

    def elapsed_seconds(self):
        now = self.get_clock().now()
        return (now.nanoseconds - self.start_time.nanoseconds) / 1e9

    def make_right_pose(self, left_pose):
        right = left_pose.copy()
        if self.mirror_right:
            right[0] = -right[0]
            right[2] = -right[2]
            right[4] = -right[4]
        right += np.deg2rad(np.asarray([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        return right

    def apply_dance_overrides(self, joints):
        overridden = np.asarray(joints, dtype=float).copy()
        overridden[1] += self.j2_offset_rad
        return overridden

    def clamp(self, joints):
        scaled = np.asarray(joints, dtype=float).copy()
        scaled[4:7] *= self.wrist_scale
        return np.clip(scaled, JOINT_LIMITS_RAD[:, 0], JOINT_LIMITS_RAD[:, 1])

    def publish_joints(self, pub, joints):
        msg = Float32MultiArray()
        msg.data = self.clamp(joints).astype(float).tolist()
        pub.publish(msg)

    def publish_action_id(self, action_id):
        msg = Int32()
        msg.data = int(action_id)
        self.action_id_pub.publish(msg)

    def publish_group_id(self):
        msg = Int32()
        msg.data = int(self.dance_group)
        self.group_id_pub.publish(msg)

    def publish_dance(self):
        if self.finished:
            return

        t = self.elapsed_seconds() * self.speed_scale
        if not self.loop and t > self.track.total_time:
            # If a next_group is configured, switch to it instead of finishing
            if getattr(self, 'next_group', 0) and self.next_group in DANCE_GROUPS and self.next_group != self.dance_group:
                self.get_logger().info(f"dance group {self.dance_group} finished; switching to group {self.next_group}")
                # switch group and reload track
                self.dance_group = self.next_group
                keyframes = DANCE_GROUPS[self.dance_group]
                if self.action_duration > 0.0:
                    keyframes = [(name, self.action_duration, joints) for name, _, joints in keyframes]
                self.track = DanceTrack(keyframes)
                # restart timing for the new group
                self.start_time = self.get_clock().now()
                t = self.elapsed_seconds() * self.speed_scale
                left, action_id, action_name = self.track.sample(t)
            else:
                self.finished = True
                left = HOME_JOINTS_RAD.copy()
                action_id = 0
                action_name = "finished"
        else:
            left, action_id, action_name = self.track.sample(t)

        left = self.apply_dance_overrides(left)
        right = self.make_right_pose(left)
        self.publish_joints(self.left_pub, left)
        self.publish_joints(self.right_pub, right)
        self.publish_action_id(action_id)
        self.publish_group_id()

        if action_id != self.last_action_id:
            self.last_action_id = action_id
            self.get_logger().info(
                f"group {self.dance_group} action {action_id:02d}/{len(self.track.keyframes):02d} {action_name} "
                f"t={t:.2f}s left_deg={np.rad2deg(self.clamp(left)).round(1).tolist()}"
            )

        beat = int(math.floor(t * 2.0))
        if beat % 4 == 0:
            self.get_logger().info(
                f"dance group={self.dance_group} action={action_id:02d}/{len(self.track.keyframes):02d} {action_name} "
                f"t={t:.2f}s left_deg={np.rad2deg(self.clamp(left)).round(1).tolist()}",
                throttle_duration_sec=1.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = NeroArmDance()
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
