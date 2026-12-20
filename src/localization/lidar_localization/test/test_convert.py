"""ROS message conversions. Needs ROS (sensor_msgs); skipped without it."""

import numpy as np
import pytest
from test_geometry import pose

pytest.importorskip('sensor_msgs.msg')

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import Transform  # noqa: E402

from lidar_localization.ros import convert  # noqa: E402


def test_cloud_round_trip():
    points = np.array([[1.0, 2.0, 3.0], [-4.0, 5.5, 0.25]])
    msg = convert.xyz_to_cloud(points, 'hero/lidar', Time(sec=3, nanosec=500))
    assert msg.header.frame_id == 'hero/lidar' and msg.width == 2
    np.testing.assert_allclose(convert.cloud_to_xyz(msg), points, atol=1e-6)


def test_pose_round_trip():
    T = pose(10.0, -2.0, 33.0, z=0.4)
    np.testing.assert_allclose(convert.pose_to_matrix(convert.matrix_to_pose(T)), T, atol=1e-9)


def test_transform_to_matrix():
    t = Transform()
    t.translation.z = 2.08
    t.rotation.w = 1.0
    np.testing.assert_allclose(convert.transform_to_matrix(t)[:3, 3], [0, 0, 2.08])


def test_pose_with_covariance():
    msg = convert.pose_with_covariance(pose(1, 2, 0), 'map', Time(sec=1), 0.5, 0.05)
    cov = np.array(msg.pose.covariance).reshape(6, 6)
    assert np.isclose(cov[0, 0], 0.25) and np.isclose(cov[5, 5], 0.0025)
    assert msg.header.frame_id == 'map'
    assert convert.stamp_to_seconds(Time(sec=2, nanosec=500_000_000)) == 2.5
