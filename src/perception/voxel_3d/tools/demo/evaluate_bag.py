#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  evaluate_bag.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""evaluate_bag.py <run folder>: scores voxel_3d on a real robot, where nothing gives the truth.

Two questions the LiDAR can answer about itself:
 same_scan  a pixel is converted to 3D and compared with the LiDAR point seen at that pixel.
            Those points built the volume, so this measures the conversion, not the sensor.
 held_out   every 10th point is kept out, a volume is built from the rest, and the kept points
            are predicted. This is the fair number for places the LiDAR did not hit.
            ZED clouds have a point at every pixel, so there 3x3 pixel tiles are kept out.
"""
import json
import sys

from frames import CFG, Frame, paths
import numpy as np

from voxel_3d.core import VoxelVolume

SIZE = {'width': 960, 'height': 600}
CAMS = ('front', 'right', 'back', 'left')


def visible(cam, pts, cell=8):
    """Pixels of the points a camera can see: the nearest one in each 8x8 pixel block."""
    uv, z = cam.project(pts), (pts - cam.position) @ cam.rotation[:, 2]
    i = np.flatnonzero(~np.isnan(uv[:, 0]))
    i = i[np.argsort(z[i])]
    _, first = np.unique((uv[i] // cell).astype(int) @ [1, 10000], return_index=True)
    return i[first], uv[i[first]]


def seen_by(f, name):
    """The points to check one camera against: its own cloud if it has one, else the LiDAR."""
    key = f'lidar_{name}'
    return f.d[key if key in f.d else 'lidar'].astype(float)


def score(e, hit):
    ok = e[hit]
    return {'points': len(e), 'median_m': round(float(np.median(ok)), 3),
            'p90_m': round(float(np.percentile(ok, 90)), 3),
            'within_0.35m_pct': round(100 * float((ok < 0.35).sum() / len(e)), 1),
            'no_answer_pct': round(100 * float((~hit).mean()), 1)}


if __name__ == '__main__':
    buf, other, rng = VoxelVolume(CFG), VoxelVolume(CFG), np.random.default_rng(0)
    rows, dts = {'same_scan': [], 'held_out': []}, []
    for p in paths(sys.argv[1]):
        f = Frame(p, buf)
        zed = 'lidar_front' in f.d
        parts = [seen_by(f, n) for n in CAMS] if zed else [seen_by(f, 'front')]
        owner = np.repeat(np.arange(len(parts)), [len(p) for p in parts])
        pts = np.concatenate(parts)
        if zed:
            tile = np.concatenate([f.d[f'tile_{n}'] for n in CAMS]) + owner * 1000000
            keep = (rng.random(4000000) < 0.1)[tile]
        else:
            keep = rng.random(len(pts)) < 0.1
        inside = f.volume.voxel_index(pts)[1]
        pts, keep, owner = pts[inside], keep[inside], owner[inside]
        idx = f.volume.voxel_index(pts)[0]
        h = pts[:, 2] - f.volume.ground[idx[:, 0], idx[:, 1]]
        ground = h < 0.15
        low = pts[:, 2] < 2.5
        origin = f.lidar_origin
        other.build(pts[~keep & ground], pts[~keep & ~ground & low], origin)
        for c, n in enumerate(CAMS):
            dts.append(abs(float(f.d[f'dt_{n}'])))
            cam = f.camera(n, **SIZE)
            mine = np.flatnonzero(owner == c) if zed else np.arange(len(pts))
            i, uv = visible(cam, pts[mine])
            i = mine[i]
            i, uv = i[low[i]], uv[low[i]]
            for name, vol, sel in (('same_scan', f.volume, np.ones(len(i), bool)),
                                   ('held_out', other, keep[i])):
                if sel.any():
                    t = pts[i[sel]]
                    r = vol.raytrace(cam.position, cam.ray(uv[sel, 0], uv[sel, 1]))
                    rows[name].append(np.column_stack([
                        np.linalg.norm(r.point - t, axis=1), r.hit, ground[i[sel]],
                        np.linalg.norm(t - cam.position, axis=1)]))
    out = {'frames': len(paths(sys.argv[1])),
           'camera_minus_lidar_time_ms': {'median': round(1e3 * float(np.median(dts)), 1),
                                          'worst': round(1e3 * max(dts), 1)}}
    for name, r in rows.items():
        r = np.concatenate(r)
        hit, g = r[:, 1] > 0, r[:, 2] > 0
        out[name] = {'ground': score(r[g, 0], hit[g]), 'obstacles': score(r[~g, 0], hit[~g])}
        for lo, hi in ((0, 5), (5, 10), (10, 20), (20, 40)):
            b = ~g & (r[:, 3] >= lo) & (r[:, 3] < hi)
            if b.sum() > 50:
                out[name][f'obstacles_{lo}_{hi}m'] = score(r[b, 0], hit[b])
    print(json.dumps(out, indent=1))
