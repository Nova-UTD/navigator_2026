# Package:   voxel_3d
# Filename:  convert.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""ROS messages <-> plain numpy."""
from array import array

from geometry_msgs.msg import Point
from navigator_msgs.msg import HeightGrid, VoxelVolume as VoxelVolumeMsg
from nav_msgs.msg import MapMetaData, OccupancyGrid
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

from voxel_3d.core import Config, VoxelVolume


def stamp_to_sec(stamp):
    """builtin_interfaces/Time -> seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def _array(code, values, dtype):
    """Fast path into a ROS array field (assigning a list or ndarray is far slower)."""
    out = array(code)
    out.frombytes(np.ascontiguousarray(values, dtype).tobytes())
    return out


def cloud_to_xyz(msg):
    """PointCloud2 -> (N, 3) float32, without non-finite points."""
    n = msg.width * msg.height
    if n == 0:
        return np.empty((0, 3), np.float32)
    offset = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}
    if not {'x', 'y', 'z'} <= set(offset):
        raise ValueError('the cloud needs float32 x, y and z fields')
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'offsets': [offset[k] for k in 'xyz'],
                      'formats': ['>f4' if msg.is_bigendian else '<f4'] * 3,
                      'itemsize': msg.point_step})
    raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.row_step)
    p = np.frombuffer(raw[:, :msg.width * msg.point_step].tobytes(), dtype)
    xyz = np.column_stack([p['x'], p['y'], p['z']]).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def xyz_to_cloud(xyz, header, intensity=False):
    """
    (N, 3) points -> PointCloud2.

    intensity=True adds a zero intensity field, for nodes that expect one.
    """
    xyz = np.asarray(xyz, np.float32).reshape(-1, 3)
    names = ['x', 'y', 'z']
    if intensity:
        names.append('intensity')
        xyz = np.column_stack([xyz, np.zeros(len(xyz), np.float32)])
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(names)]
    step = 4 * len(names)
    return PointCloud2(header=header, height=1, width=len(xyz), fields=fields, point_step=step,
                       row_step=step * len(xyz), is_dense=True, data=_array('B', xyz, np.float32))


def transform_to_matrix(t):
    """geometry_msgs/Transform -> 4x4."""
    q = np.array([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
    x, y, z, w = q / np.linalg.norm(q)
    out = np.eye(4)
    out[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                   [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                   [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    out[:3, 3] = t.translation.x, t.translation.y, t.translation.z
    return out


def _bits(mask):
    """Bool array -> one bit each, lowest bit first."""
    return _array('B', np.packbits(mask.ravel(), bitorder='little'), np.uint8)


def _unbits(data, n):
    """Undo _bits. n: how many there were."""
    return np.unpackbits(np.frombuffer(data, np.uint8), count=n, bitorder='little')


def volume_to_msg(volume, header):
    """VoxelVolume -> message."""
    cfg, state = volume.cfg, volume.state
    nx, ny, nz = cfg.shape
    return VoxelVolumeMsg(
        header=header, resolution=cfg.resolution, nx=nx, ny=ny, nz=nz,
        origin=Point(x=cfg.x_min, y=cfg.y_min, z=cfg.z_min),
        occupied=_bits(state == volume.OCCUPIED), free=_bits(state == volume.FREE),
        occupied_boxes=_array('B', volume.boxes, np.uint8),
        inferred=_bits(state == volume.INFERRED),
        ground=_array('f', volume.ground, np.float32),
        ground_measured=_bits(volume.ground_measured))


def msg_to_volume(msg, reuse=None):
    """Rebuild a VoxelVolume. Pass the previous one as `reuse` to avoid allocating it again."""
    res = round(msg.resolution, 6)  # float32 -> the decimal it came from
    shape, origin = (msg.nx, msg.ny, msg.nz), (msg.origin.x, msg.origin.y, msg.origin.z)
    v = reuse
    if v is None or (v.cfg.shape, v.cfg.origin, v.cfg.resolution) != (shape, origin, res):
        hi = [round(o + n * res, 6) for o, n in zip(origin, shape)]
        v = VoxelVolume(Config(resolution=res, x_min=origin[0], x_max=hi[0], y_min=origin[1],
                               y_max=hi[1], z_min=origin[2], z_max=hi[2]))
    n, columns = msg.nx * msg.ny * msg.nz, msg.nx * msg.ny
    state = (_unbits(msg.occupied, n) * v.OCCUPIED + _unbits(msg.free, n) * v.FREE
             + _unbits(msg.inferred, n) * v.INFERRED)
    v.load(state, np.frombuffer(msg.ground, np.float32), _unbits(msg.ground_measured, columns),
           stamp_to_sec(msg.header.stamp), np.frombuffer(msg.occupied_boxes, np.uint8))
    return v


def _grid_info(cfg, header):
    """Size and position of the top-down grid."""
    nx, ny, _ = cfg.shape
    info = MapMetaData(map_load_time=header.stamp, resolution=cfg.resolution, width=nx, height=ny)
    info.origin.position.x, info.origin.position.y = cfg.x_min, cfg.y_min
    info.origin.orientation.w = 1.0
    return info


def flat_to_occupancy(flat, cfg, header):
    """Flat -> OccupancyGrid."""
    return OccupancyGrid(header=header, info=_grid_info(cfg, header),
                         data=_array('b', flat.occupancy_grid_data(), np.int8))


def flat_to_heights(flat, volume, header):
    """Flat and the ground -> HeightGrid. Transposed, because ROS grids go row by row (y)."""
    def layer(a):
        return _array('f', a.T, np.float32)
    return HeightGrid(
        header=header, info=_grid_info(volume.cfg, header),
        occupancy=_array('b', flat.grid.T, np.int8), ground=layer(volume.ground),
        bottom=layer(flat.bottom), top=layer(flat.top), overhead=layer(flat.overhead),
        source=_array('B', flat.source.T, np.uint8))


def points_to_array(points):
    """List of geometry_msgs/Point -> (N, 3)."""
    return np.array([(p.x, p.y, p.z) for p in points], np.float64).reshape(-1, 3)


def array_to_points(xyz):
    """(N, 3) -> list of geometry_msgs/Point."""
    return [Point(x=x, y=y, z=z) for x, y, z in xyz.tolist()]
