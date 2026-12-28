"""Everything that happens for one LiDAR frame."""
from typing import NamedTuple

import numpy as np

from .grids import Flat, flatten
from .memory import VoxelMemory
from .volume import VoxelVolume


class Frame(NamedTuple):
    flat: Flat
    remembered: np.ndarray  # (N, 3) points not seen in this frame, base_link


class Pipeline:
    def __init__(self, cfg):
        self.cfg = cfg
        self.volume = VoxelVolume(cfg)
        self.memory = VoxelMemory(cfg)
        self._last = None  # (time, position)

    def step(self, ground, obstacles, lidar_origin, world_from_base, now):
        """world_from_base: 4x4 pose at `now`, or None if unknown (then memory isn't used)."""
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
