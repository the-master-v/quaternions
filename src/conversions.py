"""Rotation conversion helpers using Hamilton scalar-first quaternions and intrinsic ZYX Euler angles.

Conventions:
- Quaternions: Hamilton scalar-first [w, x, y, z], right-handed.
- Euler angles: intrinsic ZYX (yaw about Z, pitch about Y, roll about X),
  i.e., R = Rz(yaw) @ Ry(pitch) @ Rx(roll), with angles in radians.
"""

import numpy as np


def normalize_quat(q: np.ndarray) -> np.ndarray:
    """Normalize a Hamilton quaternion [w, x, y, z] to unit length."""
    q = np.asarray(q, dtype=float)
    if q.shape != (4,):
        raise ValueError(f"Expected quaternion of shape (4,), got {q.shape}.")
    norm = np.linalg.norm(q)
    if norm == 0.0:
        raise ValueError("Cannot normalize a zero-norm quaternion.")
    return q / norm


def euler_zyx_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert intrinsic ZYX Euler angles (radians) to a unit quaternion [w, x, y, z]."""
    cr, sr = np.cos(0.5 * roll), np.sin(0.5 * roll)
    cp, sp = np.cos(0.5 * pitch), np.sin(0.5 * pitch)
    cy, sy = np.cos(0.5 * yaw), np.sin(0.5 * yaw)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return normalize_quat(np.array([w, x, y, z], dtype=float))


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """Convert a Hamilton quaternion [w, x, y, z] to a 3x3 rotation matrix."""
    w, x, y, z = normalize_quat(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def euler_zyx_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert intrinsic ZYX Euler angles (radians) to a 3x3 rotation matrix."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def matrix_to_euler_zyx(R: np.ndarray, tol: float = 1e-6) -> tuple[float, float, float]:
    """Convert a 3x3 rotation matrix to intrinsic ZYX Euler angles (roll, pitch, yaw) in radians."""
    R = np.asarray(R, dtype=float)
    if R.shape != (3, 3):
        raise ValueError(f"Expected rotation matrix of shape (3, 3), got {R.shape}.")

    sin_pitch = np.clip(-R[2, 0], -1.0, 1.0)
    pitch = float(np.arcsin(sin_pitch))

    if abs(R[2, 0]) < 1.0 - tol:
        roll = float(np.arctan2(R[2, 1], R[2, 2]))
        yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        # Gimbal lock: set roll = 0 and solve for yaw
        roll = 0.0
        yaw = float(np.arctan2(-R[0, 1], R[1, 1]))

    return roll, pitch, yaw