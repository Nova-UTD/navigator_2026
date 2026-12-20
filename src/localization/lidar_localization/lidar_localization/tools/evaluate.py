"""Score localization against CARLA's true pose.

Replay a recorded drive through the localizer (no ROS needed) and score it:

    ros2 run lidar_localization evaluate <bag> --map <map_dir> --out <results_dir>

Or score poses the live node published, recorded in the same bag:

    ros2 run lidar_localization evaluate <bag> --estimate-topic /localization/lidar_pose --map <map_dir>

The bag needs the lidar topic (replay only) and /tf + /tf_static with CARLA's
true pose (map -> hero). Writes summary.md, per_scan.csv and error_plot.png.
"""

import argparse
import csv
import os
import sys
import time

import numpy as np

from ..core.config import load_config, read_params_file
from ..core.localizer import Localizer
from ..core.map_db import check_compatible, load_map
from ..core.scoring import compute_errors, first_fix, fit_rigid_2d, path_length, summarize
from ..core.tf_buffer import TransformLookupError
from . import bag_io
from .build_map import add_common_args, resolve


def replay(bag, names, config, db, tf, max_threads=0):
    """Run the localizer over every scan. Returns scan stamps, true poses, estimates and timings."""
    localizer = Localizer(config, db, max_threads=max_threads)
    scan_stamps, scan_truth, est_stamps, estimates, step_ms, matches = [], [], [], [], [], []
    for i, scan in enumerate(bag_io.iter_scans(bag, names['lidar_topic'], names['vehicle_frame'], config, tf,
                                               names['map_frame'], names['truth_frame'])):
        t0 = time.perf_counter()
        result = localizer.step(scan.points)
        step_ms.append((time.perf_counter() - t0) * 1000.0)
        scan_stamps.append(scan.stamp)
        scan_truth.append(scan.truth_pose)
        if result.matched:
            matches.append((scan.stamp, result.match_chunk, result.match_inliers, result.match_jump_m))
        if result.pose is not None:
            est_stamps.append(scan.stamp)
            estimates.append(result.pose)
        if i % 100 == 0:
            print(f'  scan {i}: {result.status.value}, {len(matches)} matches', flush=True)
    return scan_stamps, scan_truth, est_stamps, estimates, step_ms, matches


def truth_at(tf, names, stamps):
    out = []
    for s in stamps:
        try:
            out.append(tf.lookup(names['map_frame'], names['truth_frame'], s))
        except TransformLookupError:
            out.append(None)
    return out


def alignment(mode, metadata, estimates, truths):
    """T_truemap_map for scoring. Returns (transform, description)."""
    if mode == 'none':
        return np.eye(4), 'none'
    if mode == 'auto' and metadata.get('mode') == 'ground_truth':
        return np.eye(4), 'none needed (ground-truth map, already in the true map frame)'
    if mode in ('auto', 'metadata') and metadata.get('truth_alignment'):
        T = np.array(metadata['truth_alignment'], dtype=float).reshape(4, 4)
        return T, 'from the map\'s metadata (true pose of the mapping drive\'s first scan)'
    if mode == 'metadata':
        raise SystemExit('--align metadata: the map has no truth_alignment in metadata.yaml')
    if mode == 'fit' or (mode == 'auto' and metadata.get('mode') == 'slam'):
        est_xy = np.stack([T[:2, 3] for T in estimates])
        true_xy = np.stack([T[:2, 3] for T in truths])
        return fit_rigid_2d(est_xy, true_xy), 'best rigid fit of the estimates onto the truth (2D)'
    return np.eye(4), 'none (map is in the true map frame)'


def write_outputs(out_dir, errors, summary, info):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'per_scan.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['stamp_s', 'distance_m', 'position_error_m', 'along_track_m', 'cross_track_m',
                    'heading_error_deg', 'jump_m'])
        for row in zip(errors.stamps, errors.distance_m, errors.position_m, errors.along_m, errors.cross_m,
                       np.degrees(errors.heading_rad), errors.jump_m):
            w.writerow([f'{v:.4f}' for v in row])
    with open(os.path.join(out_dir, 'summary.md'), 'w') as f:
        f.write(markdown(summary, info))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        ax[0].plot(errors.distance_m, errors.position_m)
        ax[0].set_ylabel('position error (m)')
        ax[1].plot(errors.distance_m, errors.cross_m, label='cross-track')
        ax[1].plot(errors.distance_m, errors.along_m, label='along-track')
        ax[1].set_ylabel('error (m)')
        ax[1].legend()
        ax[2].plot(errors.distance_m, np.degrees(errors.heading_rad))
        ax[2].set_ylabel('heading error (deg)')
        ax[2].set_xlabel('distance driven (m)')
        for a in ax:
            a.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, 'error_plot.png'), dpi=120)
        plt.close(fig)
    except ImportError:
        pass


def markdown(summary, info) -> str:
    lines = ['# Localization score', '']
    for key, value in info.items():
        lines.append(f'- **{key}:** {value}')
    if summary:
        lines += ['', '| | RMSE | median | p95 | max |', '| --- | --- | --- | --- | --- |']
        for key, label in (('position_m', 'Position (m)'), ('cross_track_m', 'Cross-track (m)'),
                           ('along_track_m', 'Along-track (m)'), ('heading_deg', 'Heading (deg)')):
            s = summary[key]
            lines.append(f'| {label} | {s["rmse"]:.3f} | {s["median"]:.3f} | {s["p95"]:.3f} | {s["max"]:.3f} |')
        jumps = summary['jumps']
        lines += ['', '**Jumps** (estimate moved more than the truth between two scans): '
                  + ', '.join(f'{k} = {v:.3f}' if isinstance(v, float) else f'{k} = {v}' for k, v in jumps.items())]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag', help='recorded drive with /tf (CARLA truth) and the lidar or estimate topic')
    parser.add_argument('--map', help='map directory (required to replay; used for alignment otherwise)')
    parser.add_argument('--estimate-topic', help='score poses recorded on this topic instead of replaying')
    parser.add_argument('--align', choices=('auto', 'metadata', 'fit', 'none'), default='auto',
                        help='how to place the map in the true map frame (auto: metadata, else a fit for slam maps)')
    parser.add_argument('--out', default='', help='directory for summary.md, per_scan.csv, error_plot.png')
    add_common_args(parser)
    args = parser.parse_args(argv)
    if not args.map and not args.estimate_topic:
        parser.error('give --map (replay) or --estimate-topic (score recorded poses)')
    if not args.truth_frame:
        parser.error('scoring needs --truth-frame (CARLA: hero)')

    config = load_config(args.params)
    names = resolve(args)
    db = load_map(args.map) if args.map else None
    metadata = db.metadata if db else {}
    if db:
        for warning in check_compatible(metadata, config):
            print(f'Warning: {warning}')

    print(f'Reading tf from {args.bag} ...')
    tf = bag_io.read_tf(args.bag)
    info = {'bag': os.path.abspath(args.bag), 'map': os.path.abspath(args.map) if args.map else '-',
            'map mode': metadata.get('mode', 'unknown')}

    if args.estimate_topic:
        recorded = bag_io.read_poses(args.bag, args.estimate_topic)
        est_stamps = [s for s, _ in recorded]
        estimates = [T for _, T in recorded]
        scan_stamps, step_ms, matches = est_stamps, [], []
        scan_truth = truth_at(tf, names, scan_stamps)
        info['source'] = f'recorded on {args.estimate_topic}'
    else:
        print(f'Replaying {names["lidar_topic"]} against {args.map} ...')
        scan_stamps, scan_truth, est_stamps, estimates, step_ms, matches = replay(args.bag, names, config, db, tf,
            int(read_params_file(args.params).get('max_threads', 0)))
        info['source'] = 'replayed through the localizer'

    truths = truth_at(tf, names, est_stamps)
    keep = [i for i, T in enumerate(truths) if T is not None]
    if not keep:
        print('No estimates with a true pose to compare against.', file=sys.stderr)
        return 1
    est_stamps = [est_stamps[i] for i in keep]
    estimates = [estimates[i] for i in keep]
    truths = [truths[i] for i in keep]

    T_align, align_note = alignment(args.align, metadata, estimates, truths)
    aligned = [T_align @ T for T in estimates]

    scan_poses = [T for T in scan_truth if T is not None]
    scan_with_truth = [s for s, T in zip(scan_stamps, scan_truth) if T is not None]
    scan_distance = path_length(scan_poses)
    est_distance = np.interp(est_stamps, scan_with_truth, scan_distance) if scan_poses else None
    errors = compute_errors(est_stamps, aligned, truths, est_distance)
    summary = summarize(errors)

    fix = first_fix(scan_with_truth, scan_distance, est_stamps)
    info.update({
        'alignment': align_note,
        'scans': len(scan_stamps),
        'scans with a pose': len(est_stamps),
        'first fix after': (f'{fix["distance_m"]:.1f} m ({fix["time_s"]:.1f} s)'
                            if fix['distance_m'] is not None else '-'),
        'distance driven': f'{scan_distance[-1]:.1f} m' if len(scan_distance) else '-',
    })
    if matches:
        jumps = [m[3] for m in matches]
        info['map matches'] = f'{len(matches)} (largest correction {max(jumps):.2f} m)'
    if step_ms:
        info['time per scan'] = (f'mean {np.mean(step_ms):.1f} ms, p95 {np.percentile(step_ms, 95):.1f} ms, '
                                 f'max {np.max(step_ms):.1f} ms')

    text = markdown(summary, info)
    print(text)
    if args.out:
        write_outputs(args.out, errors, summary, info)
        print(f'Wrote {args.out}/summary.md, per_scan.csv, error_plot.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
