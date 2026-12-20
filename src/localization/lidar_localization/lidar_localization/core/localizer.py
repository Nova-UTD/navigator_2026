"""Find the car on a prebuilt LiDAR map (Aaroh's localization.py, without ROS).

Every scan:
1. KISS-ICP updates the car's motion (odometry).
2. The scan is added to the current chunk (core/chunker.py).
3. When a chunk is complete (about every local_map_range_m metres), MapClosures
   looks for the stored chunk it matches. On a match, Open3D ICP refines it and
   the car's pose on the map is: matched chunk's pose * offset to the live chunk
   * the current scan's pose within the live chunk.
4. Between matches the pose is carried forward with KISS-ICP's motion.

No pose is given until the first match, i.e. for the first local_map_range_m
metres or more.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional

import numpy as np
import open3d as o3d
from kiss_icp.kiss_icp import KissICP
from map_closures.map_closures import MapClosures

from .chunker import Chunker
from .config import Config
from .geometry import invert
from .backends import closures_config, kiss_config
from .map_db import MapDatabase


class Status(Enum):
    WAITING = 'waiting for first match'
    LOCALIZED = 'localized'


@dataclass
class Result:
    pose: Optional[np.ndarray]  # 4x4 pose of the car in the map frame, None until the first match
    status: Status
    matched: bool = False  # a map match happened on this scan
    match_chunk: Optional[int] = None  # which stored chunk it matched
    match_inliers: int = 0
    match_jump_m: float = 0.0  # how far the pose moved because of this match


class Localizer:
    def __init__(self, config: Config, db: MapDatabase, max_threads: int = 0):
        if len(db) == 0:
            raise ValueError('The map has no local maps')
        self.config = config
        self.db = db
        self.odometry = KissICP(kiss_config(config, max_threads))
        self.closures = MapClosures(closures_config(config))
        for index, points in enumerate(db.points):
            self.closures.match_and_add(index, points)
        self.num_db_chunks = len(db)
        self.next_chunk_id = self.num_db_chunks  # live chunks are numbered after the stored ones
        self.chunker = Chunker(config)
        self.pose: Optional[np.ndarray] = None
        self.matches = 0

    @property
    def status(self) -> Status:
        return Status.WAITING if self.pose is None else Status.LOCALIZED

    def step(self, points: np.ndarray) -> Result:
        """Process one scan: points in the car's frame, already range filtered.

        Every scan matters: KISS-ICP predicts each scan's motion from the previous one, so
        missing scans (a gap of several steps) can make it lock onto the wrong answer.
        """
        self.odometry.register_frame(points, None)
        scan_pose = self.odometry.last_pose  # in KISS-ICP's own frame
        result = Result(pose=None, status=self.status)

        chunk = self.chunker.add(points, scan_pose)
        if chunk is not None:
            closure = self.closures.match_and_add(self.next_chunk_id, chunk.points)
            self.next_chunk_id += 1
            # Only matches against the stored map count, not against chunks added while driving.
            if (closure.number_of_inliers > self.config.closure_inliers_threshold
                    and closure.source_id < self.num_db_chunks):
                chunk_on_map = self._refine(closure.pose, closure.source_id, chunk.points)
                new_pose = chunk_on_map @ invert(chunk.pose) @ scan_pose
                if self.pose is not None:
                    predicted = self.pose @ self.odometry.last_delta
                    result.match_jump_m = float(np.linalg.norm(new_pose[:3, 3] - predicted[:3, 3]))
                self.pose = new_pose
                self.matches += 1
                result.matched = True
                result.match_chunk = int(closure.source_id)
                result.match_inliers = int(closure.number_of_inliers)

        if self.pose is not None and not result.matched:
            self.pose = self.pose @ self.odometry.last_delta

        result.status = self.status
        result.pose = None if self.pose is None else self.pose.copy()
        return result

    # --- read-only views for visualization (the node publishes these when publish_debug is on)

    @property
    def odometry_pose(self) -> np.ndarray:
        """Where KISS-ICP alone thinks the car is, in KISS-ICP's own (drifting) frame."""
        return self.odometry.last_pose.copy()

    def map_from_odometry(self) -> Optional[np.ndarray]:
        """T_map_odometry: places KISS-ICP's frame on the map, using the current estimate."""
        return None if self.pose is None else self.pose @ invert(self.odometry.last_pose)

    def kiss_local_map(self) -> np.ndarray:
        """KISS-ICP's rolling local map (what each scan is lined up with), in KISS-ICP's frame."""
        return np.asarray(self.odometry.local_map.point_cloud())

    def live_chunk(self) -> np.ndarray:
        """The chunk being built right now, in KISS-ICP's frame."""
        return self.chunker.current_points()

    def _refine(self, guess: np.ndarray, ref_index: int, query_points: np.ndarray) -> np.ndarray:
        """Pose of the live chunk's origin on the map, refined with ICP from MapClosures' guess."""
        ref = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.db.points[ref_index]))
        query = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(query_points))
        icp = o3d.pipelines.registration.registration_icp(
            ref, query, self.config.icp_max_correspondence_m, guess,
            o3d.pipelines.registration.TransformationEstimationPointToPoint())
        return self.db.poses[ref_index] @ invert(icp.transformation)
