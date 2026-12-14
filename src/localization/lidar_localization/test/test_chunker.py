import numpy as np
from test_geometry import pose

from lidar_localization.core.chunker import Chunker
from lidar_localization.core.cloud import range_filter
from lidar_localization.core.geometry import invert, transform_points


def world_points():
    """Two walls of points along a straight road, 8 m either side, every 0.5 m."""
    xs = np.arange(-20.0, 200.0, 0.5)
    zs = np.arange(0.0, 3.0, 0.5)
    walls = [np.array([[x, side, z] for x in xs for z in zs]) for side in (-8.0, 8.0)]
    return np.vstack(walls)


def scans_along_x(config, step_m=2.0, count=80):
    world = world_points()
    for i in range(count):
        car = pose(i * step_m, 0.0, 0.0)
        points = transform_points(world, invert(car))
        yield car, range_filter(points, config.min_range_m, config.max_range_m)


def test_chunks_close_after_local_map_range(config):
    chunker = Chunker(config)
    chunks, close_at = [], []
    for car, points in scans_along_x(config):
        chunk = chunker.add(points, car)
        if chunk is not None:
            chunks.append(chunk)
            close_at.append(car[0, 3])
    assert len(chunks) >= 2
    # The first chunk starts at the first scan and closes once the car is past local_map_range_m.
    np.testing.assert_allclose(chunks[0].pose, pose(0, 0, 0))
    assert close_at[0] > config.local_map_range_m
    assert close_at[0] - config.local_map_range_m <= 2.0
    # The next chunk starts where the previous one closed.
    np.testing.assert_allclose(chunks[1].pose[:3, 3], [close_at[0], 0, 0])


def test_chunk_points_land_on_the_world(config):
    world = world_points()
    chunker = Chunker(config)
    for car, points in scans_along_x(config):
        chunk = chunker.add(points, car)
        if chunk is not None:
            break
    placed = transform_points(chunk.points, chunk.pose)
    # Every stored point is within a voxel of a real wall point.
    nearest = np.array([np.min(np.linalg.norm(world - p, axis=1)) for p in placed[::25]])
    assert nearest.max() < config.voxel_size_m
    assert len(chunk.points) > 100


def test_ground_truth_map_records_each_chunks_true_pose(config):
    from lidar_localization.core.map_builder import Scan, build_map
    scans = [Scan(stamp=0.2 * i, points=pts, truth_pose=car) for i, (car, pts) in enumerate(scans_along_x(config))]
    result = build_map(scans, 'ground_truth', config)
    assert len(result.truth_poses) == len(result.points) >= 2
    for truth, raw in zip(result.truth_poses, result.raw_poses):
        np.testing.assert_allclose(truth, raw)  # in ground_truth mode a chunk's pose is its true pose
