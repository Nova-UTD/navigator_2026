"""Score localization runs against CARLA's truth and write reports (runs inside the navigator container).

    report.py <run_dir>                        -> <run_dir>/report/index.html (+ PNGs, summary.md, per_scan.csv)
    report.py <run_dir> <run_dir> ... --compare <out_dir>
                                               -> also <out_dir>/index.html comparing the runs

A run directory is what `loc localize` writes: info.json + a bag with the localizer's output
(/localization/lidar_pose, /localization/debug/*) and CARLA's true pose (/tf).
"""
import argparse
import base64
import csv
import html
import io
import json
import os
import shutil
import sys

import warnings

import matplotlib
matplotlib.use('Agg')
warnings.filterwarnings('ignore', message='Unable to import Axes3D')  # harmless, from two matplotlib installs
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402
from pathlib import Path  # noqa: E402

from lidar_localization.core.geometry import wrap_angle, yaw_of  # noqa: E402
from lidar_localization.core.map_db import global_map, load_map  # noqa: E402
from lidar_localization.core.scoring import compute_errors, path_length, summarize  # noqa: E402
from lidar_localization.core.tf_buffer import TransformLookupError  # noqa: E402
from lidar_localization.tools import bag_io  # noqa: E402

TARGET_M = 0.3  # lane-level target for position and sideways error
COLOURS = {'truth': '#2b7bff', 'estimate': '#ff6a1a', 'match': '#d62728', 'map': '#9a9a9a', 'odometry': '#b04dff'}


# ---------------------------------------------------------------- reading a run

def read_strings(bag, topic):
    out = []
    with AnyReader([Path(bag)], default_typestore=bag_io.TYPESTORE) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            return out
        for conn, _, raw in reader.messages(connections=conns):
            try:
                out.append(json.loads(reader.deserialize(raw, conn.msgtype).data))
            except (ValueError, AttributeError):
                pass
    return out


class Run:
    def __init__(self, run_dir):
        self.dir = os.path.realpath(run_dir)
        info_file = os.path.join(self.dir, 'info.json')
        if not os.path.isfile(info_file):
            sys.exit(f'{self.dir} is not a localization run (no info.json)')
        self.info = json.load(open(info_file))
        self.name = os.path.basename(self.dir)
        self.bag = os.path.join(self.dir, 'bag')
        self.map = load_map(self.info['map_dir'])
        self.mode = self.map.metadata.get('mode', 'unknown')
        meta_align = self.map.metadata.get('truth_alignment')
        self.alignment = np.array(meta_align, dtype=float).reshape(4, 4) if (
            self.mode == 'slam' and meta_align) else np.eye(4)
        ref = self.info.get('reference_dir') or ''
        self.reference = load_map(ref) if (self.mode == 'slam' and ref and os.path.isdir(ref)) else None

        tf = bag_io.read_tf(self.bag)
        estimates = bag_io.read_poses(self.bag, '/localization/lidar_pose')
        self.steps = read_strings(self.bag, '/localization/debug/step')
        self.matches = read_strings(self.bag, '/localization/debug/match')

        def truth(t):
            try:
                return tf.lookup('map', 'hero', t)
            except TransformLookupError:
                return None

        # The true path at every scan (for distance driven and the first fix).
        scan_stamps = [s['stamp'] for s in self.steps] or [t for t, _ in estimates]
        pairs = [(t, truth(t)) for t in scan_stamps]
        pairs = [(t, T) for t, T in pairs if T is not None]
        if not pairs:
            sys.exit(f'{self.name}: no true pose in the recording (was /tf recorded?)')
        self.scan_t = np.array([t for t, _ in pairs])
        self.truth_path = [T for _, T in pairs]
        self.scan_dist = path_length(self.truth_path)

        # Estimates paired with the truth at the same time, in CARLA's frame.
        kept = [(t, self.alignment @ E, truth(t)) for t, E in estimates]
        kept = [k for k in kept if k[2] is not None]
        self.est_t = np.array([k[0] for k in kept])
        self.est = [k[1] for k in kept]
        self.est_truth = [k[2] for k in kept]
        dist = np.interp(self.est_t, self.scan_t, self.scan_dist) if len(kept) else np.zeros(0)
        self.errors = compute_errors(self.est_t, self.est, self.est_truth, dist) if kept else None
        self.summary = summarize(self.errors) if kept else {}
        for m in self.matches:
            m['distance_m'] = float(np.interp(m['stamp'], self.scan_t, self.scan_dist))

    # -- headline numbers

    def numbers(self):
        n = {'run': self.name, 'town': self.info.get('town'), 'map': self.mode,
             'distance_m': round(float(self.scan_dist[-1]), 1), 'scans': len(self.scan_t),
             'scans_with_pose': len(self.est_t), 'map_matches': len(self.matches)}
        if len(self.est_t):
            n['first_fix_m'] = round(float(np.interp(self.est_t[0], self.scan_t, self.scan_dist)), 1)
            n['first_fix_s'] = round(float(self.est_t[0] - self.scan_t[0]), 1)
            for key, label in (('position_m', 'position'), ('cross_track_m', 'sideways'),
                               ('along_track_m', 'along'), ('heading_deg', 'heading')):
                s = self.summary[key]
                n[f'{label}_rmse'] = round(s['rmse'], 3)
                n[f'{label}_p95'] = round(s['p95'], 3)
                n[f'{label}_max'] = round(s['max'], 3)
            n['within_target_pct'] = round(100.0 * float(np.mean(self.errors.position_m <= TARGET_M)), 1)
        if self.matches:
            corr = [m['correction_m'] for m in self.matches[1:]]  # the first match has nothing to correct
            n['largest_correction_m'] = round(max(corr), 2) if corr else 0.0
        if self.steps:
            missed = self.missed_scans()
            n['scans_missed'] = missed
            n['scans_missed_pct'] = round(100.0 * missed / (missed + len(self.steps)), 1)
            ms = np.array([s['step_ms'] for s in self.steps])
            n['step_ms_mean'] = round(float(ms.mean()), 1)
            n['step_ms_p95'] = round(float(np.percentile(ms, 95)), 1)
            n['step_ms_max'] = round(float(ms.max()), 1)
            if 'behind_ms' in self.steps[0]:  # runs recorded since the node got per-scan timing
                col = lambda k: np.array([s[k] for s in self.steps], dtype=float)
                total, behind = col('total_ms'), col('behind_ms')
                n['scan_ms_mean'] = round(float(total.mean()), 1)
                n['scan_ms_p95'] = round(float(np.percentile(total, 95)), 1)
                n['behind_ms_median'] = round(float(np.median(behind)), 1)
                n['behind_ms_p95'] = round(float(np.percentile(behind, 95)), 1)
                n['behind_ms_max'] = round(float(behind.max()), 1)
                n['late_ms_p95'] = round(float(np.percentile(col('late_ms'), 95)), 1)
                n['step_cores_median'] = round(float(np.median(col('step_cores'))), 1)
                n['scans_waiting_max'] = int(col('waiting').max())
        q = self.map_quality()
        if q is not None and len(q['error_m']):
            n['slam_map_error_median_m'] = round(float(np.median(q['error_m'])), 2)
            n['slam_map_error_p95_m'] = round(float(np.percentile(q['error_m'], 95)), 2)
            if q['kind'] == 'chunks':
                n['slam_map_heading_error_max_deg'] = round(float(np.max(np.abs(q['heading_deg']))), 1)
            n['slam_map_error_measured_by'] = q['kind']
        return n

    def missed_scans(self):
        """Scans that never reached the localizer: gaps in the processed scans' times."""
        t = np.array([s['stamp'] for s in self.steps])
        if len(t) < 3:
            return 0
        d = np.diff(t)
        normal = float(np.median(d))
        return int(np.sum(np.maximum(np.round(d / normal) - 1, 0)))

    def map_points(self, voxel=1.0):
        pts = global_map(self.map, voxel)
        return pts @ self.alignment[:3, :3].T + self.alignment[:3, 3]

    _quality = False

    def map_quality(self):
        """How far a SLAM map is from the truth, or None for a ground_truth map.

        Chunks (maps built since truth_poses.txt exists): each chunk's pose against CARLA's true
        pose where that chunk started. That's the honest measure: it's what a localizer following
        the map inherits.
        Points (older maps): each SLAM point's distance to the nearest correct-map point, without
        the road surface. With the road surface in, nearly every point has a road point near it,
        and a map tens of metres off still looked fine (0.11 m).
        """
        if self._quality is not False:
            return self._quality
        self._quality = None
        if self.mode != 'slam':
            return None
        truth = self.map.truth_poses
        if truth and any(t is not None for t in truth):
            rows = [(self.alignment @ P, T) for P, T in zip(self.map.poses, truth) if T is not None]
            est = np.array([A[:2, 3] for A, _ in rows])
            tru = np.array([T[:2, 3] for _, T in rows])
            heading = np.degrees([float(wrap_angle(yaw_of(A) - yaw_of(T))) for A, T in rows])
            self._quality = {'kind': 'chunks', 'error_m': np.linalg.norm(est - tru, axis=1),
                             'heading_deg': heading, 'slam_xy': est, 'true_xy': tru}
        elif self.reference is not None:
            from scipy.spatial import cKDTree
            slam = self.map_points(0.5)
            ref = global_map(self.reference, 0.25)
            slam, ref = slam[slam[:, 2] > 0.5], ref[ref[:, 2] > 0.5]   # leave out the road surface
            d, _ = cKDTree(ref[:, :2]).query(slam[:, :2])
            self._quality = {'kind': 'points', 'error_m': d, 'slam_xyz': slam}
        return self._quality


# ---------------------------------------------------------------- pictures

def png(fig):
    buf = io.BytesIO()
    fig.savefig(buf, format='png', dpi=110, bbox_inches='tight')
    plt.close(fig)
    return buf.getvalue()


def match_lines(ax, run):
    for i, m in enumerate(run.matches):
        ax.axvline(m['distance_m'], color=COLOURS['match'], lw=0.8, ls=':', alpha=0.7,
                   label='map match' if i == 0 else None)


def fig_top_down(run):
    fig, ax = plt.subplots(figsize=(9, 9))
    pts = run.map_points(1.0)
    ax.scatter(pts[:, 0], pts[:, 1], s=0.3, c=COLOURS['map'], alpha=0.5, label=f'{run.mode} map', rasterized=True)
    tp = np.array([T[:2, 3] for T in run.truth_path])
    ax.plot(tp[:, 0], tp[:, 1], color=COLOURS['truth'], lw=2.5, label='true path (CARLA)')
    if len(run.est):
        ep = np.array([T[:2, 3] for T in run.est])
        ax.plot(ep[:, 0], ep[:, 1], color=COLOURS['estimate'], lw=1.3, label='estimate')
    for i, m in enumerate(run.matches):
        k = int(np.argmin(np.abs(run.scan_t - m['stamp'])))
        ax.plot(*run.truth_path[k][:2, 3], 'o', ms=7, mfc='none', mec=COLOURS['match'], mew=2,
                label='map match' if i == 0 else None)
    ax.plot(*tp[0], '*', ms=16, color='#2ca02c', label='start')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.legend(loc='best', markerscale=2)
    ax.grid(alpha=0.25)
    ax.set_title('Where the car went vs where the localizer thought it was')
    return png(fig)


def fig_errors(run):
    e = run.errors
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    ax[0].plot(e.distance_m, e.position_m, color='#333', lw=1)
    ax[0].axhline(TARGET_M, color='#2ca02c', ls='--', lw=1, label=f'lane-level target ({TARGET_M} m)')
    ax[0].set_ylabel('position error (m)')
    ax[1].plot(e.distance_m, e.cross_m, color='#1f77b4', lw=1, label='sideways (+ = left)')
    ax[1].plot(e.distance_m, e.along_m, color='#ff7f0e', lw=1, label='along (+ = ahead)')
    ax[1].axhline(0, color='#888', lw=0.6)
    ax[1].set_ylabel('error (m)')
    ax[2].plot(e.distance_m, np.degrees(e.heading_rad), color='#9467bd', lw=1)
    ax[2].set_ylabel('heading error (°)')
    ax[2].set_xlabel('distance driven (m)')
    for a in ax:
        match_lines(a, run)
        a.grid(alpha=0.25)
        a.legend(loc='upper right', fontsize=8)
    ax[0].set_title('Error along the drive (dotted red = map matches; a sawtooth means drift between matches)')
    return png(fig)


def fig_distribution(run):
    e = run.errors
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    ax[0].hist(e.position_m, bins=50, color='#555')
    ax[0].axvline(TARGET_M, color='#2ca02c', ls='--', label=f'{TARGET_M} m target')
    ax[0].set_xlabel('position error (m)')
    ax[0].set_ylabel('scans')
    ax[0].legend()
    for values, label, colour in ((e.position_m, 'position', '#333'), (np.abs(e.cross_m), 'sideways', '#1f77b4')):
        x = np.sort(values)
        ax[1].plot(x, np.arange(1, len(x) + 1) / len(x) * 100, color=colour, label=label)
    ax[1].axvline(TARGET_M, color='#2ca02c', ls='--')
    ax[1].set_xlabel('error (m)')
    ax[1].set_ylabel('% of scans at or below')
    ax[1].legend()
    for a in ax:
        a.grid(alpha=0.25)
    fig.suptitle('How the error is spread')
    return png(fig)


def fig_corrections(run):
    fig, ax = plt.subplots(figsize=(11, 3.2))
    if run.matches:
        d = [m['distance_m'] for m in run.matches]
        c = [m['correction_m'] for m in run.matches]
        ax.bar(d, c, width=max(3.0, (max(d) - min(d)) / 80 if len(d) > 1 else 3), color=COLOURS['match'])
        ax.set_xlabel('distance driven when the match happened (m)')
    ax.set_ylabel('correction (m)')
    ax.grid(alpha=0.25)
    ax.set_title('How far each map match moved the estimate (= drift since the previous match)')
    return png(fig)


def fig_timing(run):
    t = np.array([s['stamp'] for s in run.steps])
    d = np.interp(t, run.scan_t, run.scan_dist)
    ms = np.array([s['step_ms'] for s in run.steps])
    if 'behind_ms' not in run.steps[0]:  # older runs: only the localizer's own time
        fig, ax = plt.subplots(1, 2, figsize=(11, 3.2), gridspec_kw={'width_ratios': [3, 1]})
        ax[0].plot(d, ms, lw=0.8, color='#444')
        ax[0].set_xlabel('distance driven (m)')
        ax[0].set_ylabel('time per scan (ms)')
        ax[1].hist(ms, bins=40, color='#444', orientation='horizontal')
        ax[1].set_xlabel('scans')
        for a in ax:
            a.grid(alpha=0.25)
        fig.suptitle('Processing time per scan (spikes = map matches)')
        return png(fig)
    col = lambda k: np.array([s[k] for s in run.steps], dtype=float)
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    ax[0].stackplot(d, col('prep_ms'), ms, col('publish_ms'), colors=['#9ecae1', '#444', '#fdae6b'],
                    labels=['reading the scan', 'localizer (KISS-ICP + matching)', 'publishing'], lw=0)
    ax[0].axhline(200, color='#d62728', ls='--', lw=1, label='time between scans (200 ms sim)')
    ax[0].set_ylabel('time per scan (ms)')
    ax[0].set_ylim(0, max(400, float(np.percentile(col('total_ms'), 99)) * 1.2))
    ax[0].legend(loc='upper left', fontsize=8, ncol=4)
    ax[0].set_title('Where each scan\'s time goes (spikes = map matches)')
    ax[1].plot(d, col('behind_ms'), lw=0.8, color='#444', label='scan arrived -> done')
    ax[1].plot(d, col('late_ms'), lw=0.8, color='#2b7bff', label='scan taken -> reached the node (sim ms)')
    ax[1].set_ylabel('ms')
    ax[1].set_xlabel('distance driven (m)')
    ax[1].legend(loc='upper left', fontsize=8)
    ax[1].set_title('How far behind the localizer is (it drops scans once it is scan_queue_size scans behind)')
    for a in ax:
        a.grid(alpha=0.25)
    return png(fig)


def fig_map_quality(run):
    q = run.map_quality()
    fig, ax = plt.subplots(1, 2, figsize=(13, 6), gridspec_kw={'width_ratios': [1.3, 1]})
    if q['kind'] == 'chunks':
        t, sl, e = q['true_xy'], q['slam_xy'], q['error_m']
        for a, b in zip(t, sl):
            ax[0].plot([a[0], b[0]], [a[1], b[1]], color='#d62728', lw=0.8, alpha=0.6)
        ax[0].plot(t[:, 0], t[:, 1], 'o', color=COLOURS['truth'], ms=5, label='where each chunk really started')
        ax[0].plot(sl[:, 0], sl[:, 1], 'o', color=COLOURS['estimate'], ms=5, label='where the SLAM map put it')
        ax[0].set_title('Each chunk of the SLAM map vs the truth (red = the error)')
        ax[0].legend(loc='best')
        idx = np.arange(len(e))
        ax[1].bar(idx, e, color='#555', label='position error (m)')
        ax[1].set_xlabel('chunk (in driving order)')
        ax[1].set_ylabel('position error (m)')
        tw = ax[1].twinx()
        tw.plot(idx, np.abs(q['heading_deg']), color='#9467bd', marker='.', lw=1, label='heading error (°)')
        tw.set_ylabel('heading error (°)')
        ax[1].set_title('Error per chunk (a jump = where the SLAM odometry broke)')
    else:
        pts, d = q['slam_xyz'], q['error_m']
        sc = ax[0].scatter(pts[:, 0], pts[:, 1], c=np.clip(d, 0, 2.0), cmap='viridis', s=0.6, rasterized=True)
        fig.colorbar(sc, ax=ax[0], label='distance to the correct map (m, capped at 2)')
        ax[0].set_title('SLAM map (no road surface), coloured by distance to the correct map')
        ax[1].hist(np.clip(d, 0, 3.0), bins=60, color='#555')
        ax[1].set_xlabel('distance to the correct map (m)')
        ax[1].set_ylabel('SLAM map points')
    ax[0].set_aspect('equal')
    for a in ax:
        a.grid(alpha=0.25)
    return png(fig)


# ---------------------------------------------------------------- report pages

CSS = '''body{font-family:system-ui,sans-serif;max-width:1150px;margin:24px auto;padding:0 16px;color:#1d1d1f}
h1{font-size:24px}h2{font-size:18px;margin-top:34px;border-bottom:1px solid #ddd;padding-bottom:4px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:10px}
.card{border:1px solid #ddd;border-radius:8px;padding:10px 12px}.card b{display:block;font-size:22px}
.card span{font-size:12px;color:#666}.good{color:#1a8f3a}.bad{color:#c0392b}.mid{color:#c27c00}
table{border-collapse:collapse;font-size:14px;margin:8px 0}td,th{border:1px solid #ddd;padding:5px 9px;text-align:left}
th{background:#f5f5f7}img{max-width:100%;border:1px solid #eee;border-radius:6px}p.note{color:#555;font-size:14px}
.verdict{font-size:16px;padding:12px 14px;border-radius:8px;background:#f5f5f7;border-left:5px solid #2b7bff}'''


def host_path(path):
    """/bags/... inside the navigator container is /storage/bags/... on the host."""
    return '/storage' + path if path.startswith('/bags/') else path


def grade(v, good=TARGET_M, bad=1.0):
    return 'good' if v <= good else 'mid' if v <= bad else 'bad'


def card(value, label, cls=''):
    return f'<div class="card"><b class="{cls}">{html.escape(str(value))}</b><span>{html.escape(label)}</span></div>'


def img(data, alt):
    return f'<img alt="{html.escape(alt)}" src="data:image/png;base64,{base64.b64encode(data).decode()}">'


def missed_warning(n):
    if n.get('scans_missed_pct', 0) >= 5:
        return (f'{n["scans_missed_pct"]:.0f}% of lidar scans never reached the localizer. KISS-ICP needs every '
                f'scan, so fix that first: the node log says whether it dropped them (too slow: see the time '
                f'per scan) or they never arrived (input_reliability must match the lidar publisher). ')
    return ''


def one_line(n):
    if 'position_rmse' not in n:
        return missed_warning(n) + 'The localizer never found itself on the map (no pose at all).'
    e, s = n['position_rmse'], n['sideways_rmse']
    lane = 'lane-level' if s <= TARGET_M and e <= TARGET_M * 1.5 else 'not lane-level yet'
    return missed_warning(n) + (f'On the {n["map"]} map the estimate was off by {e:.2f} m on average (RMSE), '
            f'{s:.2f} m sideways: {lane} (target {TARGET_M} m). {n["within_target_pct"]:.0f}% of scans '
            f'were within {TARGET_M} m.')


def write_run_report(run):
    out = os.path.join(run.dir, 'report')
    os.makedirs(out, exist_ok=True)
    n = run.numbers()
    figs = {}
    figs['top_down'] = fig_top_down(run)
    if run.errors is not None:
        figs['errors'] = fig_errors(run)
        figs['distribution'] = fig_distribution(run)
    figs['corrections'] = fig_corrections(run)
    if run.steps:
        figs['timing'] = fig_timing(run)
    if run.map_quality() is not None:
        figs['map_quality'] = fig_map_quality(run)
    for k, data in figs.items():
        open(os.path.join(out, f'{k}.png'), 'wb').write(data)

    cards = ''
    if 'position_rmse' in n:
        cards += card(f'{n["position_rmse"]:.2f} m', 'position error (RMSE)', grade(n['position_rmse']))
        cards += card(f'{n["sideways_rmse"]:.2f} m', 'sideways error (RMSE)', grade(n['sideways_rmse']))
        cards += card(f'{n["heading_rmse"]:.2f}°', 'heading error (RMSE)', grade(n['heading_rmse'], 1.0, 3.0))
        cards += card(f'{n["within_target_pct"]:.0f}%', f'scans within {TARGET_M} m')
        cards += card(f'{n["first_fix_m"]:.0f} m', 'driven before the first fix')
    cards += card(n['map_matches'], 'map matches')
    if 'largest_correction_m' in n:
        cards += card(f'{n["largest_correction_m"]:.2f} m', 'largest correction (jump)',
                      grade(n['largest_correction_m'], 0.5, 2.0))
    if 'step_ms_mean' in n:
        cards += card(f'{n["step_ms_mean"]:.0f} ms', 'mean localizer time per scan (budget 200 ms)')
    if 'behind_ms_p95' in n:
        cards += card(f'{n["behind_ms_p95"]:.0f} ms', 'how far behind (p95, arrived -> done)',
                      grade(n['behind_ms_p95'] / 1000.0, 0.4, 1.5))
    if 'slam_map_error_median_m' in n:
        cards += card(f'{n["slam_map_error_median_m"]:.2f} m', 'SLAM map vs the truth (median)',
                      grade(n['slam_map_error_median_m']))
    if 'scans_missed' in n:
        cards += card(f'{n["scans_missed_pct"]:.0f}%', f'scans that never arrived ({n["scans_missed"]})',
                      'good' if n['scans_missed_pct'] < 1 else 'mid' if n['scans_missed_pct'] < 5 else 'bad')

    rows = ''.join(f'<tr><th>{html.escape(k)}</th><td>{html.escape(str(v))}</td></tr>' for k, v in n.items())
    sections = [
        ('Paths', 'top_down', 'Blue is where the car really drove (CARLA\'s truth), orange is the estimate. Red '
                              'circles are where the localizer matched a chunk of the map.'),
        ('Error along the drive', 'errors', 'Sideways error is what puts the car in the wrong lane. Between map '
                                            'matches the estimate runs on KISS-ICP alone, so error that climbs '
                                            'and drops at each match is drift between matches.'),
        ('Error spread', 'distribution', ''),
        ('Corrections at each match', 'corrections', 'Each bar is how far a map match moved the estimate.'),
        ('Time per scan', 'timing', 'The simulator gives 200 ms per scan; the Ouster gives 50-100 ms. If a '
                                    'scan takes longer than that, scans wait; once scan_queue_size are waiting, '
                                    'the oldest is dropped.'),
        ('SLAM map quality', 'map_quality', 'How far the SLAM map itself is from the truth. A localizer that '
                                            'follows this map perfectly is still off by this much, so this is '
                                            'the floor for the SLAM run\'s error.'),
    ]
    body = ''.join(f'<h2>{t}</h2>' + (f'<p class="note">{d}</p>' if d else '') + img(figs[k], t)
                   for t, k, d in sections if k in figs)
    page = (f'<!doctype html><html><head><meta charset="utf-8"><title>Localization: {run.name}</title>'
            f'<style>{CSS}</style></head><body><h1>Localization run {html.escape(run.name)}</h1>'
            f'<p>{html.escape(str(n.get("town")))}, {html.escape(run.mode)} map: '
            f'<code>{html.escape(host_path(run.info["map_dir"]))}</code></p>'
            f'<div class="verdict">{html.escape(one_line(n))}</div><h2>Key numbers</h2>'
            f'<div class="cards">{cards}</div>{body}<h2>All numbers</h2><table>{rows}</table></body></html>')
    open(os.path.join(out, 'index.html'), 'w').write(page)
    json.dump(n, open(os.path.join(out, 'numbers.json'), 'w'), indent=2)
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write(f'# Localization run {run.name}\n\n{one_line(n)}\n\n| | |\n|---|---|\n')
        f.writelines(f'| {k} | {v} |\n' for k, v in n.items())
    if run.errors is not None:
        e = run.errors
        with open(os.path.join(out, 'per_scan.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['stamp_s', 'distance_m', 'position_error_m', 'along_m', 'sideways_m', 'heading_deg', 'jump_m'])
            for row in zip(e.stamps, e.distance_m, e.position_m, e.along_m, e.cross_m,
                           np.degrees(e.heading_rad), e.jump_m):
                w.writerow([f'{v:.4f}' for v in row])
    return out, n


def write_comparison(runs, numbers, out):
    """A comparison page that carries its own copy of each run's report, linked with relative paths,
    so the folder works wherever it's copied or opened (a browser that can only read your home
    folder, another machine, a zip)."""
    os.makedirs(out, exist_ok=True)
    for run in runs:
        shutil.copytree(os.path.join(run.dir, 'report'), os.path.join(out, run.name), dirs_exist_ok=True)
    fig, ax = plt.subplots(figsize=(11, 4))
    for run in runs:
        if run.errors is not None:
            ax.plot(run.errors.distance_m, run.errors.position_m, lw=1, label=f'{run.name} ({run.mode} map)')
    ax.axhline(TARGET_M, color='#2ca02c', ls='--', lw=1, label=f'{TARGET_M} m target')
    ax.set_xlabel('distance driven (m)')
    ax.set_ylabel('position error (m)')
    ax.grid(alpha=0.25)
    ax.legend()
    ax.set_title('Position error, all runs')
    overlay = png(fig)
    open(os.path.join(out, 'errors.png'), 'wb').write(overlay)

    keys = ['map', 'town', 'distance_m', 'position_rmse', 'position_p95', 'sideways_rmse', 'heading_rmse',
            'within_target_pct', 'first_fix_m', 'map_matches', 'largest_correction_m', 'step_ms_mean',
            'slam_map_error_median_m', 'scans_missed_pct']
    head = ''.join(f'<th>{html.escape(n["run"])}</th>' for n in numbers)
    rows = ''.join(f'<tr><th>{k}</th>' + ''.join(f'<td>{n.get(k, "-")}</td>' for n in numbers) + '</tr>'
                   for k in keys)
    verdict = compare_verdict(numbers)
    page = (f'<!doctype html><html><head><meta charset="utf-8"><title>Localization comparison</title>'
            f'<style>{CSS}</style></head><body><h1>Localization comparison</h1>'
            f'<div class="verdict">{html.escape(verdict)}</div><h2>Side by side</h2>'
            f'<table><tr><th></th>{head}</tr>{rows}</table>{img(overlay, "errors")}'
            + ''.join(f'<p><a href="{html.escape(r.name)}/index.html">{html.escape(r.name)} full report</a></p>'
                      for r in runs)
            + '</body></html>')
    open(os.path.join(out, 'index.html'), 'w').write(page)
    return verdict


def compare_verdict(numbers):
    gt = [n for n in numbers if n['map'] == 'ground_truth' and 'position_rmse' in n]
    slam = [n for n in numbers if n['map'] == 'slam' and 'position_rmse' in n]
    if not gt or not slam:
        return 'Compare a ground_truth run with a slam run (same town) to see whether the localizer or the map ' \
               'is the problem.'
    lossy = [n for n in (gt[0], slam[0]) if n.get('scans_missed_pct', 0) >= 5]
    if lossy:
        which = ' and '.join(f'{n["scans_missed_pct"]:.0f}% on the {n["map"]} run' for n in lossy)
        return (f'Lidar scans never reached the localizer ({which}). KISS-ICP needs every scan, so fix that '
                f'first (input_reliability must match the lidar publisher): until then these numbers are not a '
                f'fair test of the localizer or the map.')
    g, s = gt[0]['position_rmse'], slam[0]['position_rmse']
    if g <= TARGET_M * 1.5 and s > 2 * g and s - g > 0.2:
        return (f'The SLAM MAP is the problem: on the perfect map the localizer is off by {g:.2f} m, on the SLAM map '
                f'by {s:.2f} m. The map costs about {s - g:.2f} m.')
    if g > TARGET_M * 1.5:
        return (f'The LOCALIZER is the problem: even on the perfect map it is off by {g:.2f} m (SLAM map: '
                f'{s:.2f} m). See where the error starts in its report: a sawtooth is drift between matches, '
                f'a sudden jump that never recovers is KISS-ICP losing track.')
    return f'Both are fine on these drives: {g:.2f} m on the perfect map, {s:.2f} m on the SLAM map.'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+')
    p.add_argument('--compare', default='', help='also write a comparison page here')
    a = p.parse_args()
    runs, numbers = [], []
    for d in a.runs:
        print(f'Scoring {d} ...', flush=True)
        run = Run(d)
        out, n = write_run_report(run)
        runs.append(run)
        numbers.append(n)
        print(f'REPORT {out}/index.html', flush=True)
        print(f'  {one_line(n)}', flush=True)
    if a.compare:
        verdict = write_comparison(runs, numbers, a.compare)
        print(f'COMPARISON {a.compare}/index.html', flush=True)
        print(f'VERDICT {verdict}', flush=True)


if __name__ == '__main__':
    main()
