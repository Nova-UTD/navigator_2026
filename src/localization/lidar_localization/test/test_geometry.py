import numpy as np
from scipy.spatial.transform import Rotation

from lidar_localization.core.geometry import (interpolate_pose, invert, pose_from_xyz_quat, transform_points,
                                              wrap_angle, xyz_quat_from_pose, yaw_of)


def pose(x, y, yaw_deg, z=0.0):
    return pose_from_xyz_quat([x, y, z], Rotation.from_euler('z', yaw_deg, degrees=True).as_quat())


def test_transform_points():
    T = pose(10, 0, 90)
    np.testing.assert_allclose(transform_points(np.array([[1.0, 0, 0]]), T), [[10, 1, 0]], atol=1e-12)


def test_invert():
    T = pose(3, -2, 37, z=1.5)
    np.testing.assert_allclose(invert(T) @ T, np.eye(4), atol=1e-12)


def test_xyz_quat_round_trip():
    T = pose(1, 2, -120, z=0.5)
    xyz, q = xyz_quat_from_pose(T)
    np.testing.assert_allclose(pose_from_xyz_quat(xyz, q), T, atol=1e-12)


def test_yaw_and_wrap():
    assert np.isclose(yaw_of(pose(0, 0, 135)), np.radians(135))
    assert np.isclose(wrap_angle(np.radians(350)), np.radians(-10))


def test_interpolate_halfway():
    mid = interpolate_pose(pose(0, 0, 0), pose(10, 0, 90), 0.5)
    np.testing.assert_allclose(mid[:3, 3], [5, 0, 0])
    assert np.isclose(yaw_of(mid), np.radians(45))
