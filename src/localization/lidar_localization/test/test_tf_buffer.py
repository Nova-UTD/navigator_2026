import numpy as np
import pytest
from test_geometry import pose

from lidar_localization.core.geometry import transform_points, yaw_of
from lidar_localization.core.tf_buffer import TransformBuffer, TransformLookupError


def carla_like_buffer():
    # map -> hero moves; hero -> hero/lidar is the mount, 2.08 m up.
    tf = TransformBuffer(tolerance_s=0.1)
    tf.add('map', 'hero', 0.0, pose(0, 0, 0))
    tf.add('map', 'hero', 1.0, pose(10, 0, 90))
    tf.add('hero', 'hero/lidar', 0.0, pose(0, 0, 0, z=2.08), static=True)
    return tf


def test_same_frame_is_identity():
    np.testing.assert_allclose(carla_like_buffer().lookup('hero', 'hero', 0.5), np.eye(4))


def test_mount_lookup():
    T = carla_like_buffer().lookup('hero', 'hero/lidar', 0.5)
    np.testing.assert_allclose(T[:3, 3], [0, 0, 2.08])


def test_interpolates_between_samples():
    T = carla_like_buffer().lookup('map', 'hero', 0.5)
    np.testing.assert_allclose(T[:3, 3], [5, 0, 0])
    assert np.isclose(yaw_of(T), np.radians(45))


def test_chain_through_the_tree():
    # A point 1 m in front of the lidar, at t=1 (car at (10, 0) facing +y).
    T = carla_like_buffer().lookup('map', 'hero/lidar', 1.0)
    np.testing.assert_allclose(transform_points(np.array([[1.0, 0, 0]]), T), [[10, 1, 2.08]], atol=1e-9)


def test_inverse_direction():
    tf = carla_like_buffer()
    np.testing.assert_allclose(tf.lookup('hero', 'map', 1.0) @ tf.lookup('map', 'hero', 1.0), np.eye(4), atol=1e-12)


def test_small_extrapolation_holds_the_nearest_value_but_large_is_an_error():
    tf = carla_like_buffer()
    np.testing.assert_allclose(tf.lookup('map', 'hero', 1.05)[:3, 3], [10, 0, 0])
    with pytest.raises(TransformLookupError):
        tf.lookup('map', 'hero', 2.0)


def test_unknown_or_unconnected_frames():
    tf = carla_like_buffer()
    tf.add('odom', 'base_link', 0.0, np.eye(4), static=True)
    with pytest.raises(TransformLookupError, match='not in the recorded tf'):
        tf.lookup('map', 'nowhere', 0.0)
    with pytest.raises(TransformLookupError, match='not connected'):
        tf.lookup('map', 'base_link', 0.0)


def test_out_of_order_samples():
    tf = TransformBuffer()
    tf.add('map', 'hero', 1.0, pose(10, 0, 0))
    tf.add('map', 'hero', 0.0, pose(0, 0, 0))
    np.testing.assert_allclose(tf.lookup('map', 'hero', 0.25)[:3, 3], [2.5, 0, 0])


def test_nearest_uses_the_closest_value_outside_the_recorded_times():
    # A mount sent on /tf that starts 0.2 s after the first scan (seen with the carla_interface bridge).
    tf = TransformBuffer(tolerance_s=0.1)
    tf.add('hero', 'hero/lidar', 11.076, pose(0, 0, 0, z=2.08))
    tf.add('hero', 'hero/lidar', 11.276, pose(0, 0, 0, z=2.08))
    with pytest.raises(TransformLookupError):
        tf.lookup('hero', 'hero/lidar', 10.876)
    np.testing.assert_allclose(tf.lookup('hero', 'hero/lidar', 10.876, nearest=True)[:3, 3], [0, 0, 2.08])
