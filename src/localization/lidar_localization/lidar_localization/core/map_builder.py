"""Build a prebuilt LiDAR map from a sequence of scans.

Two modes, sharing the same chunking (core/chunker.py); only where the scan
poses come from differs:

- slam: KISS-ICP odometry, MapClosures loop closures and a g2o pose graph, as in
  Aaroh's offline_lidar_slam.py. Works on any recording, including the real car.
  The map's frame starts at the first scan, not at the stack's map frame.
- ground_truth: the true pose of each scan (CARLA only). The map is correct
  everywhere and already in the stack's map frame.
"""

from dataclasses import dataclass, field
from typing import Callable, Iterable, List, Optional

import numpy as np
from kiss_icp.kiss_icp import KissICP
from map_closures.map_closures import MapClosures

from .backends import closures_config, kiss_config, pose_graph_information
from .chunker import Chunker
from .config import Config
from .geometry import invert
from .pose_graph import PoseGraphOptimizer

MODES = ('slam', 'ground_truth')


@dataclass
class Scan:
    stamp: float  # s
    points: np.ndarray  # (N, 3) in the car's frame, already range filtered
    truth_pose: Optional[np.ndarray] = None  # 4x4 true pose of the car in the map frame, if known


@dataclass
class BuildResult:
    points: List[np.ndarray] = field(default_factory=list)  # per chunk, in the chunk's frame
    poses: List[np.ndarray] = field(default_factory=list)  # per chunk, final (optimized) pose
    raw_poses: List[np.ndarray] = field(default_factory=list)  # per chunk, before optimization
    scans_used: int = 0
    scans_skipped: int = 0  # ground_truth mode: scans with no true pose
    loop_closures: int = 0
    # True pose of each chunk's origin (None where unknown), to measure how far a SLAM map
    # is off, chunk by chunk. For scoring only.
    truth_poses: List[Optional[np.ndarray]] = field(default_factory=list)
    # T_truemap_map: places this map in the true map frame, from the first scan
    # that has a true pose (identity for ground_truth maps). For scoring only:
    # the car never knows it.
    truth_alignment: Optional[np.ndarray] = None


def build_map(scans: Iterable[Scan], mode: str, config: Config,
              progress: Optional[Callable[[int], None]] = None, max_threads: int = 0) -> BuildResult:
    if mode not in MODES:
        raise ValueError(f'Unknown mode "{mode}", expected one of {MODES}')
    result = BuildResult()
    chunker = Chunker(config)
    odometry = KissICP(kiss_config(config, max_threads)) if mode == 'slam' else None
    closures = MapClosures(closures_config(config)) if mode == 'slam' else None
    graph = PoseGraphOptimizer() if mode == 'slam' else None
    information = pose_graph_information(config)

    origin_truth = None  # true pose of the scan the current chunk started at
    for scan in scans:
        if progress:
            progress(result.scans_used + result.scans_skipped)
        if mode == 'ground_truth':
            if scan.truth_pose is None:
                result.scans_skipped += 1
                continue
            pose = scan.truth_pose
        else:
            odometry.register_frame(scan.points, None)
            pose = odometry.last_pose
        if result.truth_alignment is None and scan.truth_pose is not None:
            result.truth_alignment = scan.truth_pose @ invert(pose)
        if result.scans_used == 0:
            origin_truth = scan.truth_pose
        result.scans_used += 1

        chunk = chunker.add(scan.points, pose)
        if chunk is None:
            continue
        index = len(result.points)
        result.points.append(chunk.points)
        result.raw_poses.append(chunk.pose)
        result.truth_poses.append(None if origin_truth is None else origin_truth.copy())
        origin_truth = scan.truth_pose  # this scan starts the next chunk
        if mode != 'slam':
            continue
        # Pin the first chunk: otherwise the optimizer is free to move and turn the whole map
        # (it moved one 41 m and 20 degrees), and the map no longer starts where its first scan was.
        graph.add_pose(index, chunk.pose, fixed=(index == 0))
        if index > 0:
            previous = result.raw_poses[index - 1]
            graph.add_relative(index - 1, index, invert(previous) @ chunk.pose, information)
        closure = closures.match_and_add(index, chunk.points)
        if closure.number_of_inliers > config.closure_inliers_threshold:
            graph.add_relative(closure.source_id, closure.target_id, invert(closure.pose), information)
            result.loop_closures += 1

    if mode == 'slam' and result.points:
        graph.run(config.pose_graph_iterations)
        result.poses = [graph.pose(i) for i in range(len(result.points))]
    else:
        result.poses = [p.copy() for p in result.raw_poses]
    return result
