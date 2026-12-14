"""Small helpers for 4x4 poses. A pose T_a_b maps points in frame b into frame a."""

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def transform_points(points: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Apply the 4x4 transform T to an (N, 3) array of points."""
    return points @ T[:3, :3].T + T[:3, 3]


def invert(T: np.ndarray) -> np.ndarray:
    """Inverse of a rigid 4x4 transform."""
    R = T[:3, :3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ T[:3, 3]
    return out


def pose_from_xyz_quat(xyz, quat_xyzw) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = xyz
    return T


def xyz_quat_from_pose(T: np.ndarray):
    """(x, y, z) and the quaternion (x, y, z, w) of a 4x4 pose."""
    return T[:3, 3].copy(), Rotation.from_matrix(T[:3, :3]).as_quat()


def yaw_of(T: np.ndarray) -> float:
    """Heading (rotation about z) of a pose, in radians."""
    return float(np.arctan2(T[1, 0], T[0, 0]))


def wrap_angle(a):
    """Wrap an angle (or array of angles) to [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def interpolate_pose(T0: np.ndarray, T1: np.ndarray, alpha: float) -> np.ndarray:
    """Pose a fraction alpha (0..1) of the way from T0 to T1: linear in position, slerp in rotation."""
    if alpha <= 0.0:
        return T0.copy()
    if alpha >= 1.0:
        return T1.copy()
    rotations = Rotation.from_matrix(np.stack([T0[:3, :3], T1[:3, :3]]))
    T = np.eye(4)
    T[:3, :3] = Slerp([0.0, 1.0], rotations)(alpha).as_matrix()
    T[:3, 3] = (1.0 - alpha) * T0[:3, 3] + alpha * T1[:3, 3]
    return T
