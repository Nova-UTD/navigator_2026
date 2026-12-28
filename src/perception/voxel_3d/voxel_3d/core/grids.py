# Package:   voxel_3d
# Filename:  grids.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""3D -> 2D (flatten) and 2D -> 3D (lift). All grids are indexed [ix, iy]: forward, left."""
from enum import IntEnum
from typing import NamedTuple

import numpy as np

from ._native import lib


class Height(IntEnum):
    """How we know a lifted cell's height."""

    NONE = 0      # the cell isn't set
    MEASURED = 1  # from LiDAR
    ASSUMED = 2   # LiDAR has nothing there, so this is a guess
    OVERHEAD = 3  # LiDAR shows only something we can drive under, with free space below


class Flat(NamedTuple):
    """Top-down view of the volume. Heights are metres above the ground in that cell."""

    grid: np.ndarray      # int8: 0 free, 100 occupied, -1 unknown
    bottom: np.ndarray    # lowest part of the obstacle, NaN if none
    top: np.ndarray       # highest part of the obstacle, NaN if none
    overhead: np.ndarray  # lowest thing we can drive under, NaN if none
    source: np.ndarray    # 0 none, 1 seen this frame, 2 remembered

    def occupancy_grid_data(self):
        """Flat data in nav_msgs/OccupancyGrid order (row = y, column = x)."""
        return self.grid.T.ravel()


class Lifted(NamedTuple):
    """A 2D grid given real heights. All arrays are (nx, ny)."""

    bottom: np.ndarray  # metres in base_link, NaN where the cell isn't set
    top: np.ndarray
    height: np.ndarray  # Height


def flatten(volume, remembered=None):
    """
    3D -> 2D, by height above the local ground.

    A cell is occupied only if something is between obstacle_min_height and clearance_height.
    Higher things (branches, signs) go in `overhead` and don't block the cell.
    """
    cfg = volume.cfg
    shape = cfg.shape[:2]
    mem = np.empty((0, 3), np.float32) if remembered is None else np.ascontiguousarray(
        np.asarray(remembered, np.float32).reshape(-1, 3))
    out = Flat(np.empty(shape, np.int8), *(np.empty(shape, np.float32) for _ in range(3)),
               np.empty(shape, np.uint8))
    lib.vx_flatten(volume._h, cfg.obstacle_min_height, cfg.clearance_height, cfg.free_max_height,
                   mem, len(mem), *out)
    return out


def lift(cells, volume, flat, surface=False):
    """
    2D -> 3D: give every set cell of a 2D grid a real height.

    cells: (nx, ny) bool. flat: flatten(volume), for the same frame.
    surface=True for things on the road (drivable area, lane lines): they follow the ground.
    """
    cells = np.asarray(cells, bool)
    if cells.shape != volume.cfg.shape[:2]:
        raise ValueError(f'cells must have shape {volume.cfg.shape[:2]}')
    ground = volume.ground
    nan = np.full(cells.shape, np.nan, np.float32)
    if surface:
        z = np.where(cells, ground, nan)
        kind = np.where(volume.ground_measured, Height.MEASURED, Height.ASSUMED)
        return Lifted(z, z.copy(), np.where(cells, kind, Height.NONE).astype(np.uint8))
    measured = cells & (flat.grid == 100)
    overhead = cells & (flat.grid == 0) & ~np.isnan(flat.overhead)
    assumed = cells & ~measured & ~overhead
    bottom = np.select([measured, overhead, assumed],
                       [ground + flat.bottom, ground + flat.overhead, ground], nan)
    # The top of an overhead object isn't tracked, only how low it hangs.
    top = np.select([measured, assumed],
                    [ground + flat.top, ground + volume.cfg.assumed_height], nan)
    kind = np.select([measured, overhead, assumed],
                     [Height.MEASURED, Height.OVERHEAD, Height.ASSUMED], Height.NONE)
    return Lifted(bottom.astype(np.float32), top.astype(np.float32), kind.astype(np.uint8))
