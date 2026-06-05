import ast

import numpy as np

from neroarm_control.constants import JOINT_LIMITS_RAD


def read_bool(node, name):
    value = node.get_parameter(name).value
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes", "on")
    return bool(value)


def read_vector(node, name, size):
    values = parameter_as_list(node.get_parameter(name).value)
    if len(values) != size:
        node.get_logger().warning(f"{name} must have {size} values; using zeros")
        return np.zeros(size, dtype=float)
    return np.asarray(values, dtype=float)


def read_direction_matrix(node, name):
    values = parameter_as_list(node.get_parameter(name).value)
    if len(values) == 7:
        matrix = np.diag(np.asarray(values, dtype=float))
    elif len(values) == 49:
        matrix = np.asarray(values, dtype=float).reshape(7, 7)
    else:
        node.get_logger().warning(
            f"{name} must have 49 values for a 7x7 matrix, or 7 values for a diagonal; using identity"
        )
        matrix = np.eye(7, dtype=float)

    determinant = float(np.linalg.det(matrix))
    if abs(determinant) < 1e-6:
        node.get_logger().warning(f"{name} is near singular; inverse feedback will use pseudo-inverse")
    return matrix


def parameter_as_list(value):
    if isinstance(value, str):
        try:
            value = ast.literal_eval(value)
        except (SyntaxError, ValueError):
            return []
    if isinstance(value, np.ndarray):
        return value.reshape(-1).tolist()
    try:
        return list(value)
    except TypeError:
        return []


def clamp_joints(joints):
    values = np.asarray(joints, dtype=float)
    return np.clip(values, JOINT_LIMITS_RAD[:, 0], JOINT_LIMITS_RAD[:, 1])


def matrix_inverse(matrix):
    try:
        return np.linalg.inv(matrix)
    except np.linalg.LinAlgError:
        return np.linalg.pinv(matrix)


class JointMapper:
    def __init__(self, direction_matrix, zero_offset):
        self.direction_matrix = np.asarray(direction_matrix, dtype=float).reshape(7, 7)
        self.inverse_direction_matrix = matrix_inverse(self.direction_matrix)
        self.zero_offset = np.asarray(zero_offset, dtype=float).reshape(7)

    def logical_to_motor(self, logical_joints):
        logical = clamp_joints(logical_joints)
        motor = self.direction_matrix @ logical + self.zero_offset
        return clamp_joints(motor)

    def motor_to_logical(self, motor_joints):
        motor = np.asarray(motor_joints, dtype=float).reshape(7)
        logical = self.inverse_direction_matrix @ (motor - self.zero_offset)
        return clamp_joints(logical)


def limit_step(current, target, max_delta):
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    delta = np.clip(target - current, -max_delta, max_delta)
    return clamp_joints(current + delta)
