#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  evaluate_carla.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Compares voxel_3d with CARLA's depth camera: pixel -> 3D, visibility, and the old method."""
import json
import sys

from frames import CFG, Frame, paths
import numpy as np

from voxel_3d.core import Hit, Visibility, VoxelVolume



def lidar_view(state, idx):
    """What the LiDAR says where the camera sees a surface: 2 hit it, 1 passed through, 0 neither."""
    occ, free = np.zeros(len(idx), bool), np.zeros(len(idx), bool)
    for off in np.ndindex(3, 3, 3):
        j = np.clip(idx + np.array(off) - 1, 0, np.array(state.shape) - 1)
        s = state[j[:, 0], j[:, 1], j[:, 2]]
        occ |= s == 2
        free |= s == 1
    return np.where(occ, 2, np.where(free, 1, 0))


def actor_boxes(folder):
    """{time: [(type, 4x4 base_link <- box centre, half size)]} from CARLA itself."""
    def mat(x, y, z, roll, pitch, yaw):  # CARLA is left-handed: flip y and the signs
        r, p, w = np.radians([roll, -pitch, -yaw])
        cr, sr, cp, sp, cw, sw = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(w), np.sin(w)
        m = np.eye(4)
        m[:3, :3] = [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                     [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                     [-sp, cp * sr, cp * cr]]
        m[:3, 3] = x, -y, z
        return m
    out = {}
    for line in open(f'{folder}/actors.jsonl'):
        try:
            row = json.loads(line)
        except ValueError:
            continue
        hero = next((mat(*a[2:8]) for a in row['actors'] if a[1]), None)
        if hero is None:
            continue
        inv = np.linalg.inv(hero)
        out[round(row['t'], 2)] = [
            (a[0], inv @ mat(*a[2:8]) @ mat(*a[8:11], 0, 0, 0), np.array(a[11:14]))
            for a in row['actors'] if not a[1]]
    return out


folder, step = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 1
u, v = (a.ravel() + 0.0 for a in np.meshgrid(np.arange(4, 800, 8), np.arange(4, 600, 8)))
buf, rows, vis, objects, speed = VoxelVolume(CFG), [], [], [], []
actors = actor_boxes(folder)
for p in paths(folder)[::step]:
    f = Frame(p, buf)
    cam, depth = f.camera('front'), f.depth
    rays = cam.ray(u, v)
    fwd = rays @ cam.rotation[:, 2]
    # CARLA pixel (i, j) covers [i, i+1), so its centre is half a pixel in
    d = depth[v.astype(int), u.astype(int)]
    cam_rays = cam.ray(u + 0.5, v + 0.5)
    truth = cam.position + cam_rays * (d / (cam_rays @ cam.rotation[:, 2]))[:, None]
    if np.isfinite(f.pose).all():
        speed.append(f.pose[:3, 3])
    all_hits = None
    centres = np.argwhere(f.volume.state == 2)
    centres = np.asarray(CFG.origin) + (centres + 0.5) * CFG.resolution
    for kind, box, half in actors.get(round(f.t, 2), []):
        if np.linalg.norm(box[:3, 3]) > 40:
            continue
        local = (truth - box[:3, 3]) @ box[:3, :3]
        on = (np.abs(local) < half + 0.1).all(1)
        if on.sum() < 6:  # hidden, or a few pixels wide
            continue
        if all_hits is None:
            all_hits = f.volume.raytrace(cam.position, cam_rays)
        near = (centres - box[:3, 3]) @ box[:3, :3]
        cell, ok = f.volume.voxel_index(centres[(np.abs(near) < half + 0.2).all(1)])
        got = on & all_hits.hit
        err = np.linalg.norm(all_hits.point[got] - truth[got], axis=1)
        objects.append([
            kind.startswith('walker'), np.linalg.norm(truth[on] - cam.position, axis=1).min(),
            len(cell) > 0, len(cell) > 0 and (f.grid[cell[:, 0], cell[:, 1]] == 100).any(),
            np.median(err) if len(err) else np.nan, got.sum() / on.sum()])
    idx, inside = f.volume.voxel_index(truth)
    dist = np.linalg.norm(truth - cam.position, axis=1)
    use = inside & (dist < 40)
    hits = f.volume.raytrace(cam.position, cam_rays[use])
    truth, idx, rng = truth[use], idx[use], dist[use]
    h = truth[:, 2] - f.volume.ground[idx[:, 0], idx[:, 1]]
    with np.errstate(divide='ignore', invalid='ignore'):  # the old way: flat, empty ground
        lam = -cam.position[2] / cam_rays[use][:, 2]
        flat = cam.position + cam_rays[use] * np.where(lam > 0, lam, np.nan)[:, None]
    rows.append(np.column_stack([
        rng, h, truth[:, 2], hits.kind, np.linalg.norm(hits.point - truth, axis=1),
        np.linalg.norm(flat - truth, axis=1), hits.distance - rng,
        lidar_view(f.volume.state, idx)]))
    # Visibility of every obstacle voxel, judged by the depth image
    occ = np.argwhere(f.volume.state == 2)
    pts = np.asarray(CFG.origin) + (occ + 0.5) * CFG.resolution
    uv = cam.project(pts)
    ok = ~np.isnan(uv[:, 0]) & (np.linalg.norm(pts - cam.position, axis=1) < 40)
    pts, uv = pts[ok], uv[ok].astype(int)
    z = (pts - cam.position) @ cam.rotation[:, 2]
    seen = z <= depth[uv[:, 1], uv[:, 0]] + 0.5
    vis.append(np.column_stack([seen, f.volume.visibility(pts, cam) == Visibility.VISIBLE]))
r, vis = np.concatenate(rows), np.concatenate(vis).astype(bool)
hit = r[:, 3] >= Hit.GROUND
road, obj = np.abs(r[:, 1]) < 0.15, r[:, 1] >= 0.3


def stats(sel, col=4):
    e = r[sel & hit, col] if col == 4 else r[sel, col]
    miss = ~hit[sel] if col == 4 else ~np.isfinite(e)
    e = e[np.isfinite(e)]
    return {'pixels': int(sel.sum()), 'median_m': round(float(np.median(e)), 3),
            'p90_m': round(float(np.percentile(e, 90)), 3),
            'within_0.35m_pct': round(100 * float((e < 0.35).sum() / sel.sum()), 1),
            'no_answer_pct': round(100 * float(miss.mean()), 1)}


out = {'frames': len(rows), 'road': stats(road), 'road_old_flat': stats(road, 5),
       'obstacles': stats(obj), 'obstacles_old_flat': stats(obj, 5),
       'obstacles_lidar_hit': stats(obj & (r[:, 7] == 2)),
       'obstacles_lidar_hit_within_20m': stats(obj & (r[:, 7] == 2) & (r[:, 0] < 20)),
       'obstacle_pixels_by_lidar_pct': {n: round(100 * float((r[obj, 7] == k).mean()), 1)
                                        for k, n in ((2, 'hit'), (1, 'passed_through'),
                                                     (0, 'never_measured'))},
       'road_height_error_m': round(float(np.median(r[road, 1])), 3),
       'visibility_agrees_pct': round(100 * float((vis[:, 0] == vis[:, 1]).mean()), 1),
       'visibility_points': len(vis),
       'hidden_called_visible_pct': round(100 * float((~vis[:, 0] & vis[:, 1]).mean()), 1),
       'visible_called_hidden_pct': round(100 * float((vis[:, 0] & ~vis[:, 1]).mean()), 1)}
for lo, hi in ((0, 10), (10, 20), (20, 30), (30, 40)):
    b = (r[:, 0] >= lo) & (r[:, 0] < hi)
    out[f'road_{lo}_{hi}m'], out[f'obstacles_{lo}_{hi}m'] = stats(road & b), stats(obj & b)
objects, speed = np.array(objects, float).reshape(-1, 6), np.array(speed)
for name, sel in (('vehicles', objects[:, 0] == 0), ('pedestrians', objects[:, 0] == 1)):
    for lo, hi in ((0, 20), (20, 40)):
        o = objects[sel & (objects[:, 1] >= lo) & (objects[:, 1] < hi)]
        if len(o):
            out[f'{name}_{lo}_{hi}m'] = {
                'sightings': len(o), 'in_volume_pct': round(100 * o[:, 2].mean(), 1),
                'in_grid_pct': round(100 * o[:, 3].mean(), 1),
                'median_position_error_m': round(float(np.nanmedian(o[:, 4])), 3)}
out['distance_driven_m'] = round(float(np.linalg.norm(np.diff(speed, axis=0), axis=1).sum()), 1)
short = obj & hit & (r[:, 6] < -0.5)
long = obj & hit & (r[:, 6] > 0.5)
out['obstacle_hits_too_near_pct'] = round(100 * float(short.sum() / obj.sum()), 1)
out['obstacle_hits_too_far_pct'] = round(100 * float(long.sum() / obj.sum()), 1)
print(json.dumps(out, indent=1))
