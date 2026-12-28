# Package:   voxel_3d
# Filename:  scene.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""A small simulated world: a (sloped) road, boxes, and the CARLA LiDAR and cameras."""
import math

import numpy as np

LIDAR = np.array([0.0, 0.0, 2.08])


def camera_pose(xyz, yaw_deg):
    """4x4 base_link <- optical (x right, y down, z forward)."""
    s, c = math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg))
    pose = np.eye(4)
    pose[:3, :3] = [[s, 0, c], [-c, 0, s], [0, -1, 0]]
    pose[:3, 3] = xyz
    return pose


def cameras():
    from voxel_3d.core import Camera
    f = 400 / math.tan(math.radians(35))
    k = [[f, 0, 400], [0, f, 300], [0, 0, 1]]
    # docker/carla-ros-bridge/launch/carla_objects.json
    spawn = {'front': ((0.7, -0.15, 1.88), 0), 'left': ((0.7, 0.15, 1.88), 70),
             'right': ((0.7, -0.15, 1.88), -70), 'back': ((-1.5, 0.0, 1.88), 180)}
    return {n: Camera(k, camera_pose(*s), 800, 600) for n, s in spawn.items()}


def scan(boxes=(), slope=0.0, origin=LIDAR, max_range=85.0, azimuths=1875, noise=0.0, seed=0):
    """
    One LiDAR sweep. boxes: (x0, y0, z0, x1, y1, z1). The ground is z = slope * x.

    Returns (ground points, obstacle points).
    """
    el = np.radians(np.linspace(-30, 10, 32))
    az = np.linspace(-np.pi, np.pi, azimuths, endpoint=False)
    el, az = (a.ravel() for a in np.meshgrid(el, az))
    d = np.column_stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (slope * origin[0] - origin[2]) / (d[:, 2] - slope * d[:, 0])
        t = np.where(t > 0, t, np.inf)
        on_ground = np.ones(len(d), bool)
        for b in boxes:
            a, c = (np.array(b[:3]) - origin) / d, (np.array(b[3:]) - origin) / d
            near, far = np.minimum(a, c).max(1), np.maximum(a, c).min(1)
            hit = (near <= far) & (near > 0) & (near < t)
            t = np.where(hit, near, t)
            on_ground &= ~hit
    ok = t < max_range
    r = t + np.random.default_rng(seed).normal(0, noise, len(t)) if noise else t
    p = origin + np.where(ok, r, 0)[:, None] * d
    return p[ok & on_ground].astype(np.float32), p[ok & ~on_ground].astype(np.float32)


def pose_at(x, y=0.0, yaw=0.0):
    """4x4 world <- base_link."""
    c, s = math.cos(yaw), math.sin(yaw)
    pose = np.eye(4)
    pose[:2, :2] = [[c, -s], [s, c]]
    pose[:2, 3] = x, y
    return pose


def to_base(box, pose):
    """Move a world box into base_link (translation only)."""
    return tuple(np.array(box) - np.tile(pose[:3, 3], 2))
