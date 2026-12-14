import numpy as np
import pytest

from lidar_localization.core.cloud import range_filter, xyz_from_buffer, xyz_to_buffer


def test_round_trip():
    points = np.array([[1.0, 2.0, 3.0], [-4.5, 0.25, 9.0]])
    data, step, fields = xyz_to_buffer(points)
    np.testing.assert_allclose(xyz_from_buffer(data, step, fields), points, atol=1e-6)


def test_reads_xyz_out_of_a_cloud_with_other_fields():
    # x, y, z, intensity (float32) then ring (uint16) and a float64 time, like an Ouster cloud.
    dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'),
                      ('ring', '<u2'), ('pad', 'V6'), ('t', '<f8')])
    rows = np.zeros(3, dtype=dtype)
    rows['x'], rows['y'], rows['z'] = [1, 2, 3], [4, 5, 6], [7, 8, 9]
    rows['intensity'], rows['ring'], rows['t'] = 100, 7, 0.05
    fields = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('ring', 16, 4), ('t', 24, 8)]
    out = xyz_from_buffer(rows.tobytes(), dtype.itemsize, fields)
    np.testing.assert_allclose(out, [[1, 4, 7], [2, 5, 8], [3, 6, 9]])


def test_drops_points_with_no_return():
    points = np.array([[1.0, 1.0, 1.0], [np.nan, 0.0, 0.0], [np.inf, 1.0, 1.0]])
    data, step, fields = xyz_to_buffer(points)
    assert xyz_from_buffer(data, step, fields).shape == (1, 3)


def test_accepts_numpy_and_list_buffers():
    points = np.array([[1.0, 2.0, 3.0]])
    data, step, fields = xyz_to_buffer(points)
    as_numpy = np.frombuffer(data, dtype=np.uint8)
    as_list = list(data)
    for buffer in (as_numpy, as_list, bytearray(data)):
        np.testing.assert_allclose(xyz_from_buffer(buffer, step, fields), points, atol=1e-6)


def test_big_endian():
    points = np.array([[1.5, -2.0, 3.25]])
    data = np.ascontiguousarray(points, dtype='>f4').tobytes()
    out = xyz_from_buffer(data, 12, [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)], is_bigendian=True)
    np.testing.assert_allclose(out, points)


def test_missing_axis_is_an_error():
    with pytest.raises(ValueError, match='"z"'):
        xyz_from_buffer(b'\x00' * 8, 8, [('x', 0, 7), ('y', 4, 7)])


def test_range_filter_keeps_points_between_min_and_max():
    points = np.array([[1.0, 0, 0], [5.0, 0, 0], [50.0, 0, 0], [100.0, 0, 0], [150.0, 0, 0]])
    kept = range_filter(points, 5.0, 100.0)
    np.testing.assert_allclose(kept[:, 0], [5.0, 50.0, 100.0])
