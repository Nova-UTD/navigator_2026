# Package:   voxel_3d
# Filename:  camera.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Pinhole camera, with the parts that never change computed once."""
from functools import cached_property

import numpy as np


class Camera:
    """
    One camera, fixed to the car.

    k: 3x3 intrinsics (CameraInfo.k).
    base_from_optical: 4x4 pose of the optical frame in base_link (tf). The optical frame has
    x right, y down, z forward.

    The cached tables stay valid because the camera and the voxel grid both move with the car.
    If the calibration changes, make a new Camera.
    """

    def __init__(self, k, base_from_optical, width, height):
        self.k = np.asarray(k, np.float64).reshape(3, 3)
        pose = np.asarray(base_from_optical, np.float64).reshape(4, 4)
        self.rotation, self.position = pose[:3, :3], pose[:3, 3]
        if not np.allclose(self.rotation @ self.rotation.T, np.eye(3), atol=1e-4):
            raise ValueError('base_from_optical does not hold a rotation')
        self.width, self.height = int(width), int(height)
        self._k_inv = np.linalg.inv(self.k)
        self._voxel_pixels = {}

    def ray(self, u, v):
        """Pixels -> (N, 3) unit directions in base_link."""
        u, v = np.broadcast_arrays(np.atleast_1d(np.asarray(u, np.float64)), v)
        d = np.stack([u, v, np.ones_like(u)], -1) @ self._k_inv.T @ self.rotation.T
        return d / np.linalg.norm(d, axis=-1, keepdims=True)

    @cached_property
    def pixel_rays(self):
        """(height, width, 3) float32 direction of every pixel, computed on first use."""
        v, u = np.mgrid[0:self.height, 0:self.width]
        return self.ray(u.ravel(), v.ravel()).reshape(
            self.height, self.width, 3).astype(np.float32)

    def project(self, points):
        """(N, 3) base_link points -> (N, 2) pixels. NaN if behind the camera or off the image."""
        p = (np.asarray(points, np.float64).reshape(-1, 3) - self.position) @ self.rotation
        with np.errstate(divide='ignore', invalid='ignore'):
            uv = (p @ self.k.T)[:, :2] / p[:, 2:3]
            ok = ((p[:, 2] > 1e-6) & (uv[:, 0] >= 0) & (uv[:, 0] < self.width)
                  & (uv[:, 1] >= 0) & (uv[:, 1] < self.height))
        uv[~ok] = np.nan
        return uv

    def voxel_pixels(self, cfg):
        """
        (nx, ny, nz, 2) int16 pixel of every voxel centre, -1 if not in view. Cached.

        For bulk work such as labelling voxels. A near voxel covers many pixels, so use
        project() for single points.
        """
        key = (cfg.shape, cfg.origin, cfg.resolution)
        if key not in self._voxel_pixels:
            nx, ny, nz = cfg.shape
            out = np.full((nx, ny, nz, 2), -1, np.int16)
            y, z = (o + (np.arange(n) + 0.5) * cfg.resolution
                    for o, n in zip(cfg.origin[1:], (ny, nz)))
            yy, zz = np.meshgrid(y, z, indexing='ij')
            for ix in range(nx):  # one slice at a time, to keep peak memory low
                x = np.full(yy.size, cfg.x_min + (ix + 0.5) * cfg.resolution)
                uv = self.project(np.column_stack([x, yy.ravel(), zz.ravel()]))
                out[ix] = np.where(np.isnan(uv), -1, uv).astype(np.int16).reshape(ny, nz, 2)
            self._voxel_pixels[key] = out
        return self._voxel_pixels[key]
