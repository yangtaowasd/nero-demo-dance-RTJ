import math

import numpy as np


JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]

REVO2_ACTUATED_JOINT_SUFFIXES = [
    "thumb_metacarpal_joint",
    "thumb_proximal_joint",
    "index_proximal_joint",
    "middle_proximal_joint",
    "ring_proximal_joint",
    "pinky_proximal_joint",
]


def revo2_joint_names(side):
    if side not in ("left", "right"):
        return []
    return [f"{side}_{suffix}" for suffix in REVO2_ACTUATED_JOINT_SUFFIXES]


# Nero physical limits for neroarm_control.
JOINT_LIMITS_DEG = np.asarray([
    [-157.0, 157.0],
    [-15.0, 190.0],
    [-160.0, 160.0],
    [-60.0, 125.0],
    [-160.0, 160.0],
    [-43.0, 58.0],
    [-90.0, 90.0],
], dtype=float)

JOINT_LIMITS_RAD = np.deg2rad(JOINT_LIMITS_DEG)

JOINT_SPEED_LIMITS_DEG_S = np.asarray([
    180.0, 180.0, 180.0, 225.0, 225.0, 225.0, 225.0,
], dtype=float)

JOINT_SPEED_LIMITS_RAD_S = np.deg2rad(JOINT_SPEED_LIMITS_DEG_S)

HOME_JOINTS_RAD = np.asarray([
    0.0,
    math.pi / 2.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
], dtype=float)

IDENTITY_DIRECTION_MATRIX = np.eye(7, dtype=float).reshape(-1).tolist()
