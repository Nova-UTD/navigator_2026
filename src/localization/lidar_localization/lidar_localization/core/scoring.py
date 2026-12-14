"""Compare estimated poses with true poses: the numbers the evaluate tool reports."""

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence

import numpy as np

from .geometry import wrap_angle, yaw_of


@dataclass
class Errors:
    stamps: np.ndarray  # s
    distance_m: np.ndarray  # distance driven (true path) at each stamp
    position_m: np.ndarray  # horizontal distance between estimate and truth
    along_m: np.ndarray  # error along the true heading (+ = estimate ahead)
    cross_m: np.ndarray  # error across the true heading (+ = estimate to the left)
    heading_rad: np.ndarray  # estimate yaw - true yaw, wrapped
    jump_m: np.ndarray  # how much more the estimate moved than the truth since the previous sample


def compute_errors(stamps: Sequence[float], estimates: Sequence[np.ndarray], truths: Sequence[np.ndarray],
                   distance_m: Optional[Sequence[float]] = None) -> Errors:
    est = np.stack(estimates)
    tru = np.stack(truths)
    d = est[:, :2, 3] - tru[:, :2, 3]
    true_yaw = np.array([yaw_of(T) for T in tru])
    along = d[:, 0] * np.cos(true_yaw) + d[:, 1] * np.sin(true_yaw)
    cross = -d[:, 0] * np.sin(true_yaw) + d[:, 1] * np.cos(true_yaw)
    heading = wrap_angle(np.array([yaw_of(T) for T in est]) - true_yaw)
    est_step = np.diff(est[:, :2, 3], axis=0)
    true_step = np.diff(tru[:, :2, 3], axis=0)
    jump = np.concatenate([[0.0], np.linalg.norm(est_step - true_step, axis=1)])
    if distance_m is None:
        distance_m = np.concatenate([[0.0], np.cumsum(np.linalg.norm(true_step, axis=1))])
    return Errors(stamps=np.asarray(stamps, dtype=float), distance_m=np.asarray(distance_m, dtype=float),
                  position_m=np.linalg.norm(d, axis=1), along_m=along, cross_m=cross,
                  heading_rad=heading, jump_m=jump)


def _stats(values: np.ndarray) -> Dict[str, float]:
    a = np.abs(values)
    return {
        'rmse': float(np.sqrt(np.mean(values ** 2))),
        'median': float(np.median(a)),
        'p95': float(np.percentile(a, 95)),
        'max': float(np.max(a)),
    }


def summarize(errors: Errors, jump_threshold_m: float = 0.5) -> Dict[str, Dict[str, float]]:
    if len(errors.position_m) == 0:
        return {}
    return {
        'position_m': _stats(errors.position_m),
        'cross_track_m': _stats(errors.cross_m),
        'along_track_m': _stats(errors.along_m),
        'heading_deg': _stats(np.degrees(errors.heading_rad)),
        'jumps': {
            'max_m': float(np.max(errors.jump_m)),
            'p95_m': float(np.percentile(errors.jump_m, 95)),
            f'count_over_{jump_threshold_m:g}m': int(np.sum(errors.jump_m > jump_threshold_m)),
        },
    }


def fit_rigid_2d(est_xy: np.ndarray, true_xy: np.ndarray) -> np.ndarray:
    """Best rotation + translation (no scale) in the ground plane that moves est_xy onto true_xy.

    Returns it as a 4x4 transform. Used to score maps whose frame isn't the true
    map frame, as in Aaroh's offline numbers ("after a rigid alignment").
    """
    if len(est_xy) < 2:
        raise ValueError('Need at least two points to fit an alignment')
    mu_e, mu_t = est_xy.mean(axis=0), true_xy.mean(axis=0)
    H = (est_xy - mu_e).T @ (true_xy - mu_t)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    T = np.eye(4)
    T[:2, :2] = R
    T[:2, 3] = mu_t - R @ mu_e
    return T


def first_fix(scan_stamps: Sequence[float], scan_distance_m: Sequence[float],
              fix_stamps: Sequence[float]) -> Dict[str, Optional[float]]:
    """How long, and how far, the car drove before the first estimate."""
    if len(scan_stamps) == 0 or len(fix_stamps) == 0:
        return {'time_s': None, 'distance_m': None}
    t0, t_fix = scan_stamps[0], fix_stamps[0]
    distance = float(np.interp(t_fix, scan_stamps, scan_distance_m)) if len(scan_distance_m) else None
    return {'time_s': float(t_fix - t0), 'distance_m': distance}


def path_length(poses: List[np.ndarray]) -> np.ndarray:
    """Cumulative horizontal distance along a sequence of poses."""
    if not poses:
        return np.zeros(0)
    xy = np.stack([T[:2, 3] for T in poses])
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
