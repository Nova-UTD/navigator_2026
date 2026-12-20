"""Save and load prebuilt LiDAR maps.

The format is Aaroh's (offline_lidar_slam.py), so maps work with his tools and ours:

    <map_dir>/
      local_maps/000000.ply, 000001.ply, ...   chunk points, each in its chunk's own frame
      optimized_poses.txt                      one flattened 4x4 pose per chunk (what the localizer uses)
      poses.txt                                chunk poses before pose-graph optimization
      metadata.yaml                            how the map was built (new; optional for old maps)
"""

import glob
import os
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np
import open3d as o3d
import yaml
from kiss_icp.voxelization import voxel_down_sample

from .config import MAP_SETTINGS, Config
from .geometry import transform_points

FORMAT_VERSION = 1


class MapMismatchError(RuntimeError):
    """The map was built with settings (or in a town) that don't match what we're localizing with."""


@dataclass
class MapDatabase:
    points: List[np.ndarray]  # per chunk, (N, 3) in the chunk's frame
    poses: List[np.ndarray]  # per chunk, 4x4 pose of the chunk in the map frame
    metadata: dict = field(default_factory=dict)
    truth_poses: Optional[List[Optional[np.ndarray]]] = None  # per chunk, CARLA's true pose (scoring only)

    def __len__(self):
        return len(self.points)


def save_map(map_dir: str, points: List[np.ndarray], poses: List[np.ndarray], metadata: dict,
             raw_poses: Optional[List[np.ndarray]] = None,
             truth_poses: Optional[List[Optional[np.ndarray]]] = None):
    if len(points) != len(poses):
        raise ValueError(f'{len(points)} chunks but {len(poses)} poses')
    chunks_dir = os.path.join(map_dir, 'local_maps')
    os.makedirs(chunks_dir, exist_ok=True)
    for old in glob.glob(os.path.join(chunks_dir, '*.ply')):
        os.remove(old)
    for i, chunk in enumerate(points):
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(chunk, dtype=np.float64)))
        o3d.io.write_point_cloud(os.path.join(chunks_dir, f'{i:06d}.ply'), cloud)
    np.savetxt(os.path.join(map_dir, 'optimized_poses.txt'), np.array([p.reshape(16) for p in poses]).reshape(-1, 16))
    raw = poses if raw_poses is None else raw_poses
    np.savetxt(os.path.join(map_dir, 'poses.txt'), np.array([p.reshape(16) for p in raw]).reshape(-1, 16))
    truth_file = os.path.join(map_dir, 'truth_poses.txt')
    if truth_poses and any(t is not None for t in truth_poses):
        rows = [np.full(16, np.nan) if t is None else t.reshape(16) for t in truth_poses]
        np.savetxt(truth_file, np.array(rows).reshape(-1, 16))
    elif os.path.exists(truth_file):
        os.remove(truth_file)
    meta = dict(metadata)
    meta.setdefault('format_version', FORMAT_VERSION)
    meta['num_local_maps'] = len(points)
    with open(os.path.join(map_dir, 'metadata.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)


def load_map(map_dir: str) -> MapDatabase:
    files = sorted(glob.glob(os.path.join(map_dir, 'local_maps', '*.ply')))
    poses_file = os.path.join(map_dir, 'optimized_poses.txt')
    if not files or not os.path.isfile(poses_file):
        raise FileNotFoundError(
            f'No map at {map_dir}: expected local_maps/*.ply and optimized_poses.txt '
            '(build one with: ros2 run lidar_localization build_map)')
    flat = np.loadtxt(poses_file, ndmin=2)
    if len(flat) != len(files):
        raise MapMismatchError(f'Map at {map_dir} has {len(files)} local maps but {len(flat)} poses')
    points = [np.asarray(o3d.io.read_point_cloud(f).points) for f in files]
    poses = [row.reshape(4, 4) for row in flat]
    metadata = {}
    meta_file = os.path.join(map_dir, 'metadata.yaml')
    if os.path.isfile(meta_file):
        with open(meta_file) as f:
            metadata = yaml.safe_load(f) or {}
    truth_poses = None
    truth_file = os.path.join(map_dir, 'truth_poses.txt')
    if os.path.isfile(truth_file):
        rows = np.loadtxt(truth_file, ndmin=2)
        if len(rows) == len(files):
            truth_poses = [None if np.isnan(r).any() else r.reshape(4, 4) for r in rows]
    return MapDatabase(points=points, poses=poses, metadata=metadata, truth_poses=truth_poses)


def map_settings(config: Config) -> dict:
    """The settings recorded in metadata.yaml when a map is built."""
    return {name: getattr(config, name) for name in MAP_SETTINGS}


def check_compatible(metadata: dict, config: Config, town: Optional[str] = None) -> List[str]:
    """Raise MapMismatchError if the map can't be used with config (or in town).

    Returns warnings for things that couldn't be checked (an old map without metadata).
    """
    if not metadata:
        return ['Map has no metadata.yaml (built by an older tool?): its settings and town are not checked']
    problems = []
    built_with = metadata.get('settings', {})
    for name in MAP_SETTINGS:
        if name not in built_with:
            problems.append(f'{name}: not recorded in the map')
            continue
        ours = getattr(config, name)
        if not np.isclose(float(built_with[name]), float(ours)):
            problems.append(f'{name}: map built with {built_with[name]}, localizer uses {ours}')
    if town and metadata.get('town') and normalize_town(metadata['town']) != normalize_town(town):
        problems.append(f'town: map is for {metadata["town"]}, but {town} is loaded')
    if problems:
        raise MapMismatchError('Map does not match: ' + '; '.join(problems))
    return []


def normalize_town(name: str) -> str:
    """'Carla/Maps/Town02', 'Town02' and 'town02' all become 'town02'."""
    return os.path.basename(str(name).rstrip('/')).lower()


def global_map(db: MapDatabase, voxel_size_m: float) -> np.ndarray:
    """All chunks placed in the map frame and thinned to one point per voxel_size_m cube (for RViz)."""
    if not db.points:
        return np.zeros((0, 3))
    placed = np.vstack([transform_points(p, T) for p, T in zip(db.points, db.poses)])
    return voxel_down_sample(placed, voxel_size_m)
