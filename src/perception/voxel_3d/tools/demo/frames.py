# Package:   voxel_3d
# Filename:  frames.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Loads frames saved by record.py or record_bag.py."""
import os
from pathlib import Path

import cv2
import numpy as np

from voxel_3d.core import Camera, Config, VoxelVolume

CFG = Config()


class Frame:
    def __init__(self, path, volume=None):
        d = np.load(path)
        self.d, self.t, self.pose = d, float(d['t']), d['pose']
        self.volume = volume or VoxelVolume(CFG)
        self.lidar_origin = d['lidar_origin'] if 'lidar_origin' in d else None
        n = int(np.prod(CFG.shape))
        occ, free, inferred = np.unpackbits(d['state'], count=3 * n).reshape(3, *CFG.shape)
        self.volume.load(occ * 2 + free + inferred * 3, d['ground'], d['ground_measured'], self.t,
                         None if os.environ.get('WHOLE_VOXELS') or 'boxes' not in d
                         else d['boxes'])
        # Back to [ix, iy]
        self.grid, self.bottom, self.top, self.overhead, self.source = (
            d[k].T for k in ('occupancy', 'bottom', 'top', 'overhead', 'source'))

    @property
    def depth(self):
        """CARLA's true depth, metres."""
        return self.d['depth_cm'] / 100.0

    def image(self, name):
        return cv2.imdecode(self.d[name], cv2.IMREAD_COLOR)

    def camera(self, name, width=800, height=600):
        return Camera(self.d[f'k_{name}'], self.d[f'pose_{name}'], width, height)


def paths(folder):
    return sorted(Path(folder).glob('frames/[0-9]*.npz'))
