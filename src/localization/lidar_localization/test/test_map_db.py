import dataclasses
import os

import numpy as np
import pytest
from test_geometry import pose

from lidar_localization.core.map_db import (MapMismatchError, check_compatible, global_map, load_map, map_settings,
                                            normalize_town, save_map)


def a_map(tmp_path, config, metadata=None):
    rng = np.random.default_rng(0)
    points = [rng.uniform(-30, 30, size=(200, 3)) for _ in range(3)]
    poses = [pose(60.0 * i, 0, 10.0 * i) for i in range(3)]
    raw = [pose(60.0 * i + 1, 0, 0) for i in range(3)]
    meta = {'mode': 'ground_truth', 'town': 'Town02', 'settings': map_settings(config)} if metadata is None else metadata
    save_map(str(tmp_path), points, poses, meta, raw_poses=raw)
    return points, poses, raw


def test_round_trip(tmp_path, config):
    points, poses, raw = a_map(tmp_path, config)
    db = load_map(str(tmp_path))
    assert len(db) == 3
    for a, b in zip(db.points, points):
        np.testing.assert_allclose(a, b)
    for a, b in zip(db.poses, poses):
        np.testing.assert_allclose(a, b)
    assert db.metadata['num_local_maps'] == 3
    assert db.metadata['format_version'] == 1
    # Aaroh's layout: optimized_poses.txt is what's loaded; poses.txt keeps the raw ones.
    np.testing.assert_allclose(np.loadtxt(tmp_path / 'poses.txt')[1].reshape(4, 4), raw[1])
    assert sorted(os.listdir(tmp_path / 'local_maps')) == ['000000.ply', '000001.ply', '000002.ply']


def test_matching_settings_and_town_pass(tmp_path, config):
    a_map(tmp_path, config)
    db = load_map(str(tmp_path))
    assert check_compatible(db.metadata, config, town='Carla/Maps/Town02') == []


def test_different_chunk_length_is_refused(tmp_path, config):
    a_map(tmp_path, config)
    db = load_map(str(tmp_path))
    other = dataclasses.replace(config, local_map_range_m=40.0)
    with pytest.raises(MapMismatchError, match='local_map_range_m'):
        check_compatible(db.metadata, other)


def test_wrong_town_is_refused(tmp_path, config):
    a_map(tmp_path, config)
    with pytest.raises(MapMismatchError, match='Town05'):
        check_compatible(load_map(str(tmp_path)).metadata, config, town='Town05')


def test_old_map_without_metadata_loads_with_a_warning(tmp_path, config):
    a_map(tmp_path, config)
    os.remove(tmp_path / 'metadata.yaml')
    db = load_map(str(tmp_path))
    assert db.metadata == {}
    assert check_compatible(db.metadata, config, town='Town02')  # a warning, not an error


def test_missing_map_is_a_clear_error(tmp_path):
    with pytest.raises(FileNotFoundError, match='build_map'):
        load_map(str(tmp_path / 'nothing'))


def test_poses_and_chunks_must_agree(tmp_path, config):
    a_map(tmp_path, config)
    os.remove(tmp_path / 'local_maps' / '000002.ply')
    with pytest.raises(MapMismatchError, match='2 local maps but 3 poses'):
        load_map(str(tmp_path))


def test_global_map_places_chunks(tmp_path, config):
    save_map(str(tmp_path), [np.array([[1.0, 0, 0]]), np.array([[1.0, 0, 0]])],
             [pose(0, 0, 0), pose(100, 0, 90)], {'settings': map_settings(config)})
    points = global_map(load_map(str(tmp_path)), 0.1)
    assert any(np.allclose(p, [1, 0, 0], atol=0.1) for p in points)
    assert any(np.allclose(p, [100, 1, 0], atol=0.1) for p in points)


def test_normalize_town():
    assert normalize_town('Carla/Maps/Town02') == normalize_town('town02') == 'town02'


def test_true_chunk_poses_round_trip(tmp_path, config):
    points = [np.zeros((3, 3)) + i for i in range(3)]
    poses = [pose(60.0 * i, 0, 0) for i in range(3)]
    truth = [pose(0, 0, 0), None, pose(121, 1, 2)]
    save_map(str(tmp_path), points, poses, {'settings': map_settings(config)}, truth_poses=truth)
    db = load_map(str(tmp_path))
    assert db.truth_poses[1] is None
    np.testing.assert_allclose(db.truth_poses[2], truth[2])


def test_map_without_true_poses_loads(tmp_path, config):
    a_map(tmp_path, config)
    assert load_map(str(tmp_path)).truth_poses is None
