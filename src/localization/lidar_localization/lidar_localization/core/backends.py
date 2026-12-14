"""Set up the libraries the localizer and map builder use, from our settings."""

import numpy as np
from kiss_icp.config import KISSConfig
from map_closures.config import MapClosuresConfig

from .config import Config


def kiss_config(config: Config, max_threads: int = 0) -> KISSConfig:
    """max_threads: CPU threads KISS-ICP's registration may use (0 = every core). Not a map setting:
    it changes speed, not results."""
    kiss = KISSConfig()
    kiss.registration.max_num_threads = int(max_threads)
    kiss.mapping.voxel_size = config.voxel_size_m
    kiss.mapping.max_points_per_voxel = config.max_points_per_voxel
    kiss.data.min_range = config.min_range_m
    kiss.data.max_range = config.max_range_m
    return kiss


def closures_config(config: Config) -> MapClosuresConfig:
    return MapClosuresConfig(inliers_threshold=config.closure_inliers_threshold)


def pose_graph_information(config: Config) -> np.ndarray:
    """How much the pose graph trusts each edge (odometry between chunks, loop closures).

    g2o's 3D edge error is [x, y, z, then rotation as quaternion x, y, z], and the quaternion part
    is about half the rotation angle. Identity weights (what the code had before) made 1 m of
    position cost the same as ~115 degrees of rotation, so the optimizer bent chunks' headings
    to absorb small position mismatches and made the map worse than KISS-ICP alone.
    """
    t = config.pose_graph_translation_stddev_m
    r = np.radians(config.pose_graph_rotation_stddev_deg) / 2.0
    return np.diag([1.0 / t ** 2] * 3 + [1.0 / r ** 2] * 3)
