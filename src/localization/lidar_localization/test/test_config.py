import dataclasses
import os

import pytest

from conftest import CONFIG_DIR
from lidar_localization.core.config import Config, load_config, read_params_file


def test_both_params_files_load():
    for name in ('params.carla.yaml', 'params.1811.yaml'):
        load_config(os.path.join(CONFIG_DIR, name))


def test_carla_and_1811_localize_with_the_same_numbers():
    # Sim and car differ only in inputs, frames and clock, never in how they localize.
    carla = load_config(os.path.join(CONFIG_DIR, 'params.carla.yaml'))
    car = load_config(os.path.join(CONFIG_DIR, 'params.1811.yaml'))
    assert carla == car


def test_params_files_have_the_same_keys():
    carla = read_params_file(os.path.join(CONFIG_DIR, 'params.carla.yaml'))
    car = read_params_file(os.path.join(CONFIG_DIR, 'params.1811.yaml'))
    assert set(carla) == set(car)


def test_missing_setting_is_an_error(config):
    values = dataclasses.asdict(config)
    del values['voxel_size_m']
    with pytest.raises(KeyError, match='voxel_size_m'):
        Config.from_mapping(values)


def test_ints_stay_ints(config):
    assert isinstance(config.max_points_per_voxel, int)
    assert isinstance(config.closure_inliers_threshold, int)
    assert isinstance(config.voxel_size_m, float)
