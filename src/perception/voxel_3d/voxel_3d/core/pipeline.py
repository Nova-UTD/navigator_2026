# Package:   voxel_3d
# Filename:  pipeline.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Everything that happens for one LiDAR frame."""
from typing import NamedTuple

import numpy as np

from .grids import Flat, flatten
from .memory import VoxelMemory
from .volume import VoxelVolume


class Frame(NamedTuple):
    """The result of one scan. The volume itself is in Pipeline.volume."""

    flat: Flat
    remembered: np.ndarray  # (N, 3) points not seen in this frame, base_link


class Pipeline:
    """
    Runs the steps for one scan in order: build the volume, update the memory, flatten.

    The ROS node, the tests and the replay tools all use this, so they behave the same.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.volume = VoxelVolume(cfg)
        self.memory = VoxelMemory(cfg)
        self._last = None  # (time, position)

    def step(self, ground, obstacles, lidar_origin, world_from_base, now):
        """
        Process one LiDAR scan and return its Frame.

        ground, obstacles: (N, 3) points in base_link, from the ground filter.
        lidar_origin: the LiDAR's position in base_link, where the rays start.
        world_from_base: 4x4 pose at `now`, or None if unknown (then memory isn't used).
        now: the scan's time in seconds. Going back in time clears the memory.
        """
        self.volume.build(ground, obstacles, lidar_origin, now)
        remembered = None
        if world_from_base is not None and self.cfg.memory_enabled:
            position = np.asarray(world_from_base)[:3, 3]
            if self._last is not None:
                dt = now - self._last[0]
                moved = np.linalg.norm(position - self._last[1])
                if dt < 0 or moved > self.cfg.max_speed * dt + 1.0:
                    self.memory.clear()
            self._last = (now, position.copy())
            self.memory.update(self.volume, world_from_base, now)
            remembered = self.memory.remembered(world_from_base, now)[0]
        if remembered is None:
            remembered = np.empty((0, 3), np.float32)
        return Frame(flatten(self.volume, remembered), remembered)
