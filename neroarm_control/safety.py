import math

import numpy as np


JOINT_ORIGINS = [
    ([0.0, 0.0, 0.138], [0.0, 0.0, 0.0]),
    ([0.0, 0.0, 0.0], [1.5707963, 3.1415926, 0.0]),
    ([0.0, -0.31, 0.0], [-1.5707963, 0.0, 3.1415926926]),
    ([0.0, 0.0, 0.0], [-1.5707963, 0.0, 3.1415926926]),
    ([0.0, -0.27001, 0.0], [1.5707963, -1.5707963, 0.0]),
    ([0.0, 0.0, 0.0], [1.5707963, -1.5707963, 0.0]),
    ([0.0, -0.0235, 0.0], [1.5707963, 0.0, 0.0]),
]

TOOL_OFFSET = np.asarray([0.0, -0.08, 0.0], dtype=float)

BASE_POSITIONS = {
    "left": np.asarray([0.0, 0.35, 0.70], dtype=float),
    "right": np.asarray([0.0, -0.35, 0.70], dtype=float),
}


def rot_x(angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return np.asarray([
        [1.0, 0.0, 0.0],
        [0.0, c, -s],
        [0.0, s, c],
    ], dtype=float)


def rot_y(angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return np.asarray([
        [c, 0.0, s],
        [0.0, 1.0, 0.0],
        [-s, 0.0, c],
    ], dtype=float)


def rot_z(angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return np.asarray([
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def transform_matrix(xyz, rpy):
    matrix = np.eye(4, dtype=float)
    roll, pitch, yaw = rpy
    matrix[:3, :3] = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
    matrix[:3, 3] = np.asarray(xyz, dtype=float)
    return matrix


def joint_rotation(angle):
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = rot_z(float(angle))
    return matrix


def mount_transform(side):
    if side == "right":
        y_offset = -0.35
        yaw = 1.5707963
    else:
        y_offset = 0.35
        yaw = -1.5707963
    return transform_matrix([0.0, y_offset, 0.70], [0.0, -1.5707963, yaw])


def nero_fk_points(side, joints):
    joints = np.asarray(joints, dtype=float).reshape(7)
    transform = mount_transform(side)
    points = [transform[:3, 3].copy()]

    for joint_angle, (xyz, rpy) in zip(joints, JOINT_ORIGINS):
        transform = transform @ transform_matrix(xyz, rpy)
        points.append(transform[:3, 3].copy())
        transform = transform @ joint_rotation(joint_angle)

    tool_transform = np.eye(4, dtype=float)
    tool_transform[:3, 3] = TOOL_OFFSET
    transform = transform @ tool_transform
    points.append(transform[:3, 3].copy())
    return points


def segment_samples(points, samples_per_segment=5):
    samples = []
    for start, end in zip(points[:-1], points[1:]):
        start = np.asarray(start, dtype=float)
        end = np.asarray(end, dtype=float)
        for index in range(1, samples_per_segment + 1):
            alpha = index / float(samples_per_segment)
            samples.append((1.0 - alpha) * start + alpha * end)
    return samples


class KeepoutSafety:
    def __init__(
        self,
        side,
        enabled=True,
        base_radius=0.18,
        base_z_min=0.50,
        base_z_max=1.05,
        center_half_x=0.28,
        center_half_y=0.45,
        center_z_min=0.50,
        center_z_max=1.35,
        own_base_ignore_radius=0.22,
    ):
        self.side = side if side in ("left", "right") else "left"
        self.enabled = bool(enabled)
        self.base_radius = float(base_radius)
        self.base_z_min = float(base_z_min)
        self.base_z_max = float(base_z_max)
        self.center_half_x = float(center_half_x)
        self.center_half_y = float(center_half_y)
        self.center_z_min = float(center_z_min)
        self.center_z_max = float(center_z_max)
        self.own_base_ignore_radius = float(own_base_ignore_radius)

    def point_is_near_own_base_anchor(self, point):
        own_base = BASE_POSITIONS[self.side]
        dist_xy = np.linalg.norm(point[:2] - own_base[:2])
        return dist_xy < self.own_base_ignore_radius

    def point_in_base_keepout(self, point):
        if not (self.base_z_min <= point[2] <= self.base_z_max):
            return False
        for side, base in BASE_POSITIONS.items():
            if side == self.side and self.point_is_near_own_base_anchor(point):
                continue
            if np.linalg.norm(point[:2] - base[:2]) <= self.base_radius:
                return True
        return False

    def point_in_center_keepout(self, point):
        if self.point_is_near_own_base_anchor(point):
            return False
        return (
            abs(point[0]) <= self.center_half_x
            and abs(point[1]) <= self.center_half_y
            and self.center_z_min <= point[2] <= self.center_z_max
        )

    def validate(self, joints):
        if not self.enabled:
            return True, "disabled"
        points = nero_fk_points(self.side, joints)
        for point in segment_samples(points[2:]):
            if self.point_in_base_keepout(point):
                return False, f"base keepout point={point.round(3).tolist()}"
            if self.point_in_center_keepout(point):
                return False, f"center keepout point={point.round(3).tolist()}"
        return True, "ok"
