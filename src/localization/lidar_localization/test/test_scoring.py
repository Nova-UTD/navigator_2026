import numpy as np
from test_geometry import pose

from lidar_localization.core.geometry import transform_points
from lidar_localization.core.scoring import compute_errors, first_fix, fit_rigid_2d, path_length, summarize


def test_along_and_cross_track_follow_the_true_heading():
    # Car facing +y; the estimate is 1 m ahead (+y) and 0.5 m to the right (+x).
    truth = [pose(0, 0, 90)]
    estimate = [pose(0.5, 1.0, 92)]
    e = compute_errors([0.0], estimate, truth)
    assert np.isclose(e.along_m[0], 1.0)
    assert np.isclose(e.cross_m[0], -0.5)  # right of the car is negative
    assert np.isclose(e.position_m[0], np.hypot(0.5, 1.0))
    assert np.isclose(np.degrees(e.heading_rad[0]), 2.0)


def test_jump_is_extra_motion_compared_to_the_truth():
    truth = [pose(0, 0, 0), pose(1, 0, 0), pose(2, 0, 0)]
    estimate = [pose(0, 0, 0), pose(1, 0, 0), pose(4, 0, 0)]  # snapped 2 m forward on the last step
    e = compute_errors([0, 1, 2], estimate, truth)
    np.testing.assert_allclose(e.jump_m, [0, 0, 2])
    assert summarize(e)['jumps']['count_over_0.5m'] == 1


def test_summary_rmse():
    truth = [pose(i, 0, 0) for i in range(4)]
    estimate = [pose(i, 1.0, 0) for i in range(4)]
    s = summarize(compute_errors(range(4), estimate, truth))
    assert np.isclose(s['position_m']['rmse'], 1.0)
    assert np.isclose(s['cross_track_m']['max'], 1.0)


def test_fit_rigid_2d_recovers_a_known_offset():
    rng = np.random.default_rng(1)
    true_xy = rng.uniform(-50, 50, size=(30, 2))
    secret = pose(12.0, -3.0, 25.0)
    # Estimates are the truth seen from a rotated, shifted frame.
    est = transform_points(np.c_[true_xy, np.zeros(30)], np.linalg.inv(secret))[:, :2]
    T = fit_rigid_2d(est, true_xy)
    np.testing.assert_allclose(T, secret, atol=1e-9)


def test_first_fix_and_path_length():
    poses = [pose(i * 2.0, 0, 0) for i in range(11)]
    distance = path_length(poses)
    assert np.isclose(distance[-1], 20.0)
    fix = first_fix(list(range(11)), distance, [6.0, 7.0])
    assert fix == {'time_s': 6.0, 'distance_m': 12.0}
