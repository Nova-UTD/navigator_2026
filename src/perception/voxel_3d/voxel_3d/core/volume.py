# Package:   voxel_3d
# Filename:  volume.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""The live voxel volume: one LiDAR frame, around the car."""
from enum import IntEnum
from typing import NamedTuple

import numpy as np

from ._native import lib


class Hit(IntEnum):
    """What a ray ran into. The first two mean nothing was measured, not that it's clear."""

    LEFT_VOLUME = 0
    MAX_DIST = 1
    GROUND = 2
    OBSTACLE = 3


class Visibility(IntEnum):
    """Whether a camera can see a point."""

    NOT_IN_IMAGE = 0
    HIDDEN = 1
    VISIBLE = 2
    UNKNOWN = 3  # nothing in the way, but the point is outside the volume (e.g. a high light)


class RayHits(NamedTuple):
    """The answer for N rays, one row per ray, in the order they were asked."""

    kind: np.ndarray      # (N,) Hit
    point: np.ndarray     # (N, 3) base_link, NaN if the ray left the volume
    distance: np.ndarray  # (N,) metres
    voxel: np.ndarray     # (N, 3) ix, iy, iz, or -1

    @property
    def hit(self):
        """(N,) True where the ray reached the ground or an obstacle."""
        return self.kind >= Hit.GROUND


def _points(p):
    """Any (N, 3 or more) array -> the contiguous (N, 3) float32 the C++ core needs."""
    p = np.asarray(p, np.float32)
    if p.size == 0:
        return np.empty((0, 3), np.float32)
    if p.ndim != 2 or p.shape[1] < 3:
        raise ValueError('points must be (N, 3)')
    return np.ascontiguousarray(p[:, :3])


class VoxelVolume:
    """
    The voxels around the car for one LiDAR scan, and the questions you can ask them.

    Fill it with build(), or with load() if another node sent it. Then use pixel_to_3d(),
    raytrace() and visibility(). All points are in base_link, metres. The data is in the C++
    core; the properties return copies.
    """

    UNKNOWN, FREE, OCCUPIED, INFERRED = 0, 1, 2, 3

    def __init__(self, cfg):
        self.cfg = cfg
        self.stamp = None
        nx, ny, nz = cfg.shape
        self._h = lib.vx_create(nx, ny, nz, cfg.resolution, *cfg.origin)
        self._state = np.ctypeslib.as_array(lib.vx_state(self._h), (nx, ny, nz))
        self._boxes = np.ctypeslib.as_array(lib.vx_boxes(self._h), (nx, ny, nz, 6))
        self._ground = np.ctypeslib.as_array(lib.vx_ground(self._h), (nx, ny))
        self._measured = np.ctypeslib.as_array(lib.vx_ground_measured(self._h), (nx, ny))

    def __del__(self):
        if getattr(self, '_h', None):
            lib.vx_destroy(self._h)
            self._h = None

    def build(self, ground_points, obstacle_points, lidar_origin, stamp=None):
        """Replace the volume with this LiDAR frame (base_link points)."""
        g, o = _points(ground_points), _points(obstacle_points)
        origin = np.array(lidar_origin, np.float64).reshape(3)
        lib.vx_build(self._h, g, len(g), o, len(o), origin, self.cfg.default_ground_z,
                     self.cfg.obstacle_min_height, self.cfg.gap_fill_angle, self.cfg.gap_fill_max)
        self.stamp = stamp

    def load(self, state, ground, ground_measured, stamp=None, boxes=None):
        """
        Restore a volume sent by another node. flatten() needs build(), so use the HeightGrid.

        boxes: the sender's `boxes`. Without them rays stop at whole voxels.
        """
        boxes = np.ascontiguousarray(np.asarray(
            [] if boxes is None else boxes, np.uint8).reshape(-1, 6))
        if len(boxes) and len(boxes) != np.count_nonzero(np.asarray(state) == self.OCCUPIED):
            raise ValueError('boxes must have one row per occupied voxel')
        nx, ny, nz = self.cfg.shape
        lib.vx_load(self._h,
                    np.ascontiguousarray(np.asarray(state, np.uint8).reshape(nx, ny, nz)),
                    np.ascontiguousarray(np.asarray(ground, np.float32).reshape(nx, ny)),
                    np.ascontiguousarray(np.asarray(ground_measured, np.uint8).reshape(nx, ny)),
                    boxes, len(boxes))
        self.stamp = stamp

    # Copies, so a result kept by a caller can't change at the next build().
    @property
    def state(self):
        """(nx, ny, nz) uint8: UNKNOWN, FREE, OCCUPIED or INFERRED (a small gap between hits)."""
        return self._state.copy()

    @property
    def boxes(self):
        """(M, 6) uint8: the filled part of each occupied voxel, low then high corner, /255."""
        return self._boxes.reshape(-1, 6)[np.flatnonzero(self._state == self.OCCUPIED)]

    @property
    def ground(self):
        """(nx, ny) ground height, metres in base_link."""
        return self._ground.copy()

    @property
    def ground_measured(self):
        """(nx, ny) True where the LiDAR saw the ground, False where it was filled in."""
        return self._measured.astype(bool)

    def thinned_cloud(self):
        """(M, 3) one point per occupied voxel: the average of the points in it."""
        out = np.empty((lib.vx_count(self._h), 3), np.float32)
        lib.vx_cloud(self._h, out)
        return out

    def voxel_index(self, points):
        """(N, 3) points -> (N, 3) indices and an (N,) mask of the ones inside the volume."""
        p = np.asarray(points, np.float64).reshape(-1, 3)
        with np.errstate(invalid='ignore'):
            i = np.floor((p - self.cfg.origin) / self.cfg.resolution)
            ok = np.all((i >= 0) & (i < self.cfg.shape), axis=1)
        return np.where(ok[:, None], i, -1).astype(np.int64), ok

    def raytrace(self, origins, directions, max_dist=None):
        """March rays to the first obstacle voxel or the exact ground surface."""
        d = np.ascontiguousarray(np.asarray(directions, np.float64).reshape(-1, 3))
        o = np.ascontiguousarray(np.broadcast_to(np.asarray(origins, np.float64), d.shape))
        far = self.cfg.max_ray_dist if max_dist is None else max_dist
        far = np.ascontiguousarray(np.broadcast_to(np.asarray(far, np.float64), len(d)))
        n = len(d)
        out = RayHits(np.empty(n, np.int32), np.empty((n, 3)), np.empty(n),
                      np.empty((n, 3), np.int32))
        lib.vx_raytrace(self._h, o, d, far, n, out.point, out.distance, out.voxel, out.kind)
        return out

    def pixel_to_3d(self, u, v, camera):
        """Pixels -> where they land in the world. voxel[:, :2] is the grid cell (ix, iy)."""
        return self.raytrace(camera.position, camera.ray(u, v))

    def visibility(self, points, camera, margin=None):
        """
        Whether the camera can see each point.

        margin: ignore obstacles this close in front of the point (metres), so an object isn't
        hidden by its own surface. For the centre of a box, pass about half its size.
        """
        p = np.asarray(points, np.float64).reshape(-1, 3)
        margin = 2 * self.cfg.resolution if margin is None else margin
        d = p - camera.position
        dist = np.linalg.norm(d, axis=1)
        in_image = ~np.isnan(camera.project(p)[:, 0])
        out = np.full(len(p), Visibility.NOT_IN_IMAGE, np.int32)
        idx = np.flatnonzero(in_image)
        hits = self.raytrace(camera.position, d[idx], np.maximum(dist[idx] - margin, 1e-3))
        out[idx] = np.select(
            [hits.hit, hits.kind == Hit.LEFT_VOLUME], [Visibility.HIDDEN, Visibility.UNKNOWN],
            Visibility.VISIBLE)
        return out
