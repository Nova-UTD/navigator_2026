#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  benchmark.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Times the core on simulated 60,000-ray LiDAR frames. Takes a few seconds."""
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'test'))
import conftest  # noqa: E402, F401  (finds or compiles the library)
import numpy as np  # noqa: E402
from scene import cameras, LIDAR, pose_at, scan, to_base  # noqa: E402

from voxel_3d.core import Config, flatten, VoxelMemory, VoxelVolume  # noqa: E402

rng = np.random.default_rng(0)
cfg, cam = Config(), cameras()['front']
xy = rng.uniform([-20, -28], [70, 28], (60, 2))
xy = xy[np.abs(xy[:, 1]) > 2.5]
boxes = [(x, y, 0, x + rng.uniform(.3, 4), y + rng.uniform(.3, 2), rng.uniform(.5, 5))
         for x, y in xy]
v, m, t = VoxelVolume(cfg), VoxelMemory(cfg), {}


def timed(name, fn):
    t0 = time.perf_counter()
    out = fn()
    t.setdefault(name, []).append((time.perf_counter() - t0) * 1e3)
    return out


for k in range(40):
    pose, now = pose_at(k * 0.8), k * 0.1
    g, o = scan([to_base(b, pose) for b in boxes], noise=0.01, seed=k)
    timed('build volume', lambda: v.build(g, o, LIDAR))
    timed('update memory', lambda: m.update(v, pose, now))
    timed('flatten', lambda: flatten(v, m.remembered(pose, now)[0]))
    u, w = rng.uniform(0, 800, 10000), rng.uniform(0, 600, 10000)
    timed('10,000 pixel rays', lambda: v.pixel_to_3d(u, w, cam))
print(f'{len(g) + len(o)} points, {len(v.thinned_cloud())} voxels, {len(m)} remembered')
for name, ms in t.items():
    print(f'{name:>18}: median {np.median(ms):5.1f} ms, worst {max(ms):5.1f} ms')
