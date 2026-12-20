import os
import sys

import pytest

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE_DIR)

from lidar_localization.core.config import load_config  # noqa: E402

CONFIG_DIR = os.path.join(PACKAGE_DIR, 'config')


@pytest.fixture
def config():
    return load_config(os.path.join(CONFIG_DIR, 'params.carla.yaml'))
