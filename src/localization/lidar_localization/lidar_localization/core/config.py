"""Settings for the localizer and the map builder, read once from config/params.*.yaml.

There are no default values here on purpose: every number lives in the params
file, with its unit and a comment. The node, build_map and evaluate all read the
same file, so a map is always built and used with the same settings.
"""

from dataclasses import asdict, dataclass, fields
from typing import Any, Mapping

import yaml

# The node name the params files are written for (the key under which
# ros__parameters live, or "/**" for every node).
NODE_NAME = 'lidar_localization'


@dataclass(frozen=True)
class Config:
    # Point filtering, applied the same way when building a map and when localizing.
    min_range_m: float
    max_range_m: float

    # KISS-ICP.
    voxel_size_m: float
    max_points_per_voxel: int

    # Local maps (map chunks) and MapClosures.
    local_map_range_m: float
    closure_inliers_threshold: int

    # Open3D ICP that refines a MapClosures match.
    icp_max_correspondence_m: float

    # Map building (slam mode).
    pose_graph_iterations: int
    pose_graph_translation_stddev_m: float
    pose_graph_rotation_stddev_deg: float

    # Fixed "how sure" reported with each pose until tracking (PR 2) computes it.
    position_stddev_m: float
    heading_stddev_rad: float

    @staticmethod
    def from_mapping(values: Mapping[str, Any]) -> 'Config':
        """Build a Config from a dict of parameter values. Every field is required."""
        missing = [f.name for f in fields(Config) if f.name not in values]
        if missing:
            raise KeyError(f'Missing localization settings: {", ".join(missing)}')
        kwargs = {}
        for f in fields(Config):
            kwargs[f.name] = int(values[f.name]) if f.type in (int, 'int') else float(values[f.name])
        return Config(**kwargs)

    def to_dict(self) -> dict:
        return asdict(self)


# Settings that change what a map looks like. A map built with different values
# than the localizer uses gives silently bad matches, so they are recorded in
# the map's metadata.yaml and checked when the map is loaded.
MAP_SETTINGS = (
    'min_range_m',
    'max_range_m',
    'voxel_size_m',
    'max_points_per_voxel',
    'local_map_range_m',
)


def read_params_file(path: str, node_name: str = NODE_NAME) -> dict:
    """Read the ros__parameters for node_name (or "/**") from a ROS 2 params file."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    for key in (node_name, '/' + node_name, '/**'):
        if key in data and 'ros__parameters' in data[key]:
            return dict(data[key]['ros__parameters'])
    raise KeyError(f'No ros__parameters for {node_name} or /** in {path}')


def load_config(path: str, node_name: str = NODE_NAME) -> Config:
    return Config.from_mapping(read_params_file(path, node_name))
