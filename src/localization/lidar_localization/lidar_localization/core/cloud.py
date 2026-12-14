"""Point cloud helpers: read x, y, z out of a PointCloud2 byte buffer, and range filtering.

This works on the raw fields of a PointCloud2 (data bytes, point_step, the list of
fields), so the same code reads clouds from a live ROS message (ros/convert.py)
and from a bag read with rosbags (tools/bag_io.py), without importing ROS.
"""

from typing import Iterable, Tuple

import numpy as np

# PointField datatype codes (from the PointCloud2 message definition) -> numpy types.
POINTFIELD_DTYPES = {
    1: np.int8,
    2: np.uint8,
    3: np.int16,
    4: np.uint16,
    5: np.int32,
    6: np.uint32,
    7: np.float32,
    8: np.float64,
}
FLOAT32 = 7

# A field as (name, offset in bytes, PointField datatype).
Field = Tuple[str, int, int]


def xyz_from_buffer(data, point_step: int, fields: Iterable[Field], is_bigendian: bool = False) -> np.ndarray:
    """Return the finite x, y, z points of a PointCloud2 buffer as an (N, 3) float64 array.

    Any other fields (intensity, ring, per-point time...) are skipped. Points with a
    NaN or infinite coordinate (no return) are dropped.
    """
    by_name = {name: (offset, datatype) for name, offset, datatype in fields}
    for axis in ('x', 'y', 'z'):
        if axis not in by_name:
            raise ValueError(f'Point cloud has no "{axis}" field (fields: {sorted(by_name)})')
    buf = _as_bytes_array(data)
    if point_step <= 0 or buf.size % point_step != 0:
        raise ValueError(f'Point cloud buffer of {buf.size} bytes is not a multiple of point_step {point_step}')
    count = buf.size // point_step
    rows = buf.reshape(count, point_step)
    order = '>' if is_bigendian else '<'
    columns = []
    for axis in ('x', 'y', 'z'):
        offset, datatype = by_name[axis]
        dtype = np.dtype(POINTFIELD_DTYPES[datatype]).newbyteorder(order)
        raw = np.ascontiguousarray(rows[:, offset:offset + dtype.itemsize])
        columns.append(raw.view(dtype).reshape(count).astype(np.float64))
    points = np.stack(columns, axis=1)
    return points[np.isfinite(points).all(axis=1)]


def _as_bytes_array(data) -> np.ndarray:
    """A flat uint8 view of bytes, bytearray, array.array, memoryview, a numpy array or a list of ints."""
    if isinstance(data, np.ndarray):
        return data.view(np.uint8).reshape(-1)
    try:
        return np.frombuffer(data, dtype=np.uint8)
    except TypeError:
        return np.asarray(data, dtype=np.uint8)


def xyz_to_buffer(points: np.ndarray):
    """Pack (N, 3) points as float32 x, y, z. Returns (data bytes, point_step, fields)."""
    packed = np.ascontiguousarray(points, dtype='<f4')
    fields = [('x', 0, FLOAT32), ('y', 4, FLOAT32), ('z', 8, FLOAT32)]
    return packed.tobytes(), 12, fields


def range_filter(points: np.ndarray, min_range_m: float, max_range_m: float) -> np.ndarray:
    """Keep points whose distance from the origin is within [min_range_m, max_range_m].

    Run on points in the car's frame: the minimum drops returns from the car
    itself, the maximum drops far returns that are sparse and noisy.
    """
    distance = np.linalg.norm(points, axis=1)
    return points[(distance >= min_range_m) & (distance <= max_range_m)]
