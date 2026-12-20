import dataclasses

import numpy as np
from test_geometry import pose

from lidar_localization.core.backends import pose_graph_information
from lidar_localization.core.geometry import yaw_of
from lidar_localization.core.pose_graph import PoseGraphOptimizer


def optimize(information, closure):
    """Three chunks 60 m apart in a line, plus one loop closure that disagrees a little."""
    graph = PoseGraphOptimizer()
    poses = [pose(0, 0, 0), pose(60, 0, 0), pose(120, 0, 0)]
    for i, p in enumerate(poses):
        graph.add_pose(i, p, fixed=(i == 0))
    graph.add_relative(0, 1, pose(60, 0, 0), information)
    graph.add_relative(1, 2, pose(60, 0, 0), information)
    graph.add_relative(0, 2, closure, information)
    graph.run(100)
    return [graph.pose(i) for i in range(3)]


def test_pinned_first_chunk_stays_put(config):
    result = optimize(pose_graph_information(config), pose(118, 2, 0))
    np.testing.assert_allclose(result[0], pose(0, 0, 0), atol=1e-9)


def test_information_weights(config):
    cfg = dataclasses.replace(config, pose_graph_translation_stddev_m=0.5, pose_graph_rotation_stddev_deg=0.6)
    info = pose_graph_information(cfg)
    np.testing.assert_allclose(np.diag(info)[:3], 4.0)                        # 1 / 0.5^2
    np.testing.assert_allclose(np.diag(info)[3:], 1 / (np.radians(0.6) / 2) ** 2)


def test_realistic_weights_keep_headings_where_identity_bends_them(config):
    # A 2 m sideways mismatch in the closure: it should be shared out in position, not by turning chunks.
    closure = pose(120, 2, 0)
    identity = optimize(np.identity(6), closure)
    realistic = optimize(pose_graph_information(config), closure)
    turn = lambda poses: max(abs(np.degrees(yaw_of(p))) for p in poses)
    # Identity weights turn the chunks ~1.9 degrees to fit the closure exactly; realistic ones turn
    # them ~0.5 degrees and leave part of the 2 m in position, where it belongs.
    assert turn(realistic) < 0.75
    assert turn(identity) > 3 * turn(realistic)
