# Package:   voxel_3d
# Filename:  config.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Settings, filled from config/params.yaml."""
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class Config:
    """All settings of the core. Frozen, so nothing can change them while it runs."""

    # The defaults match config/params.yaml, which explains each one (a test checks this).
    resolution: float = 0.2
    x_min: float = -20.0
    x_max: float = 40.0
    y_min: float = -30.0
    y_max: float = 30.0
    z_min: float = -2.0
    z_max: float = 6.0
    default_ground_z: float = 0.0
    max_ray_dist: float = 60.0
    gap_fill_angle: float = 0.03
    gap_fill_max: int = 4
    obstacle_min_height: float = 0.15
    clearance_height: float = 2.5
    free_max_height: float = 1.0
    assumed_height: float = 2.0
    memory_enabled: bool = True
    memory_s: float = 2.0
    clear_after_misses: int = 3
    max_speed: float = 30.0

    def __post_init__(self):
        if self.resolution <= 0:
            raise ValueError('resolution must be positive')
        if min(self.shape) < 2:
            raise ValueError('each axis of the volume needs at least 2 voxels')
        if not self.obstacle_min_height < self.clearance_height:
            raise ValueError('obstacle_min_height must be below clearance_height')

    @classmethod
    def from_dict(cls, params):
        """Make a Config from a dict, and fail on names that don't exist (typos)."""
        unknown = set(params) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f'unknown settings: {sorted(unknown)}')
        return cls(**params)

    @property
    def shape(self):
        """(nx, ny, nz)."""
        return tuple(int(round((hi - lo) / self.resolution)) for lo, hi in (
            (self.x_min, self.x_max), (self.y_min, self.y_max), (self.z_min, self.z_max)))

    @property
    def origin(self):
        """Low corner of the volume in base_link, metres."""
        return (self.x_min, self.y_min, self.z_min)
