"""Cut a stream of scans into local maps ("chunks") of about local_map_range_m metres.

This is the logic from Aaroh's offline_lidar_slam.py and localization.py, in one
place so the map builder (both modes) and the live localizer cut chunks exactly
the same way. MapClosures matches chunks by their bird's-eye density images, so
a database chunk and a live chunk only match if they are built alike.

Each chunk's points are stored in the chunk's own frame, whose origin is the
pose of the first scan of the chunk. The chunk's pose says where that origin is.
"""

from dataclasses import dataclass
from typing import Optional

import numpy as np
from kiss_icp.mapping import VoxelHashMap
from kiss_icp.voxelization import voxel_down_sample

from .config import Config
from .geometry import invert, transform_points


@dataclass
class Chunk:
    points: np.ndarray  # (N, 3), in the chunk's own frame
    pose: np.ndarray  # 4x4 pose of the chunk's origin in the frame the scan poses are given in


class Chunker:
    def __init__(self, config: Config):
        self.config = config
        self._local_map = self._new_voxel_map()
        self._origin: Optional[np.ndarray] = None  # pose of the current chunk's origin

    def _new_voxel_map(self) -> VoxelHashMap:
        return VoxelHashMap(
            voxel_size=self.config.voxel_size_m,
            max_distance=self.config.max_range_m,
            max_points_per_voxel=self.config.max_points_per_voxel,
        )

    def current_points(self) -> np.ndarray:
        """Points of the chunk being built, in the frame the scan poses are given in (for visualization)."""
        if self._origin is None:
            return np.zeros((0, 3))
        return transform_points(np.asarray(self._local_map.point_cloud()), self._origin)

    def add(self, points: np.ndarray, pose: np.ndarray) -> Optional[Chunk]:
        """Add one scan (points in the car's frame) taken at pose. Returns a Chunk when one is complete.

        A chunk is complete once the car is more than local_map_range_m from the
        chunk's origin. The points near the car carry over into the next chunk,
        which starts at the current scan.
        """
        if self._origin is None:
            self._origin = pose.copy()
        scan = voxel_down_sample(points, self.config.voxel_size_m * 0.5)
        scan_in_chunk = invert(self._origin) @ pose
        self._local_map.add_points(transform_points(scan, scan_in_chunk))

        if np.linalg.norm(scan_in_chunk[:3, 3]) <= self.config.local_map_range_m:
            return None

        chunk = Chunk(points=self._local_map.point_cloud(), pose=self._origin.copy())
        # Start the next chunk at this scan, keeping the points still near the car.
        self._local_map.remove_far_away_points(scan_in_chunk[:3, 3])
        kept = self._local_map.point_cloud()
        self._local_map = self._new_voxel_map()
        self._local_map.add_points(transform_points(kept, invert(pose) @ self._origin))
        self._origin = pose.copy()
        return chunk
