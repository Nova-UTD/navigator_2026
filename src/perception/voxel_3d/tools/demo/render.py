#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  render.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""
render.py carla|robot|trip <out.mp4> <cards.json> <run folder> [run folder ...]

Draws saved voxel_3d output as a video. The probe pixels are fixed for the whole video.
"""
import json
from multiprocessing import Pool
from pathlib import Path
import subprocess
import sys

import cv2
from evaluate_bag import SIZE, seen_by, visible
from frames import CFG, Frame, paths
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml

from voxel_3d.core import Hit, VoxelVolume

W, H = 1920, 1080
EGO = (-2.4, -1.1, 2.4, 1.1)  # CARLA's Model 3, x_min y_min x_max y_max
ROBOT_CLEARANCE = yaml.safe_load((Path(__file__).parents[2] / 'config/robot.yaml').read_text())[
    'voxel_3d']['ros__parameters']['clearance_height']
BG, INK, DIM = (24, 20, 18), (240, 240, 240), (170, 165, 160)  # BGR
GOOD, NEAR, FAR, NONE = (90, 200, 90), (70, 70, 235), (235, 140, 50), (200, 80, 200)
ROAD, OBST, OVER, MEM = (95, 120, 80), (60, 80, 235), (230, 110, 190), (40, 170, 250)
PROBES = [(400, 520), (200, 420), (600, 420), (130, 290), (400, 310), (690, 290)]
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans{}.ttf'
_fonts, _buf = {}, []


def texts(img, items):
    """items: (x, y, text, size, colour, bold)."""
    p = Image.fromarray(img[:, :, ::-1])
    d = ImageDraw.Draw(p)
    for x, y, s, size, colour, bold in items:
        f = _fonts.setdefault((size, bold), ImageFont.truetype(
            FONT.format('-Bold' if bold else ''), size))
        d.text((x, y), s, font=f, fill=tuple(colour[::-1]))
    img[:] = np.asarray(p)[:, :, ::-1]


def heat(d, far=30.0):
    x = np.clip(255 - np.nan_to_num(d) / far * 255, 0, 255).astype(np.uint8)
    return cv2.applyColorMap(x.reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)


def blend(img, colour, mask, a=0.5):
    c = cv2.resize(colour, img.shape[1::-1], interpolation=cv2.INTER_NEAREST)
    m = cv2.resize(mask.astype(np.uint8), img.shape[1::-1], interpolation=cv2.INTER_NEAREST) > 0
    img[m] = (img[m] * (1 - a) + c[m] * a).astype(np.uint8)


def view3d(f, w, h, eye, target, clearance, fov=62):
    """The voxels as cubes, seen from behind and above the car."""
    img = np.full((h, w, 3), BG, np.uint8)
    eye, fwd = np.array(eye, float), np.array(target, float) - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1])
    right /= np.linalg.norm(right)
    rot = np.stack([right, np.cross(fwd, right), fwd])
    focal = w / 2 / np.tan(np.radians(fov / 2))

    def project(p):
        c = (p - eye) @ rot.T
        return c[..., :2] / np.maximum(c[..., 2:], 1e-3) * focal + [w / 2, h / 2], c[..., 2]

    def quads(corners, colour):  # (N, 4, 3), far to near
        uv, z = project(corners)
        ok = (z > 0.5).all(1) & (np.abs(uv) < 6000).all((1, 2))
        for i in np.flatnonzero(ok)[np.argsort(-z[ok].mean(1))]:
            cv2.fillConvexPoly(img, uv[i].astype(np.int32), colour[i].tolist())

    n, v = 4, f.volume  # ground in 0.8 m tiles
    gx, gy = np.meshgrid(np.arange(0, CFG.shape[0] - n, n), np.arange(0, CFG.shape[1] - n, n),
                         indexing='ij')
    gx, gy = gx.ravel(), gy.ravel()
    ground, x0 = v.ground, np.asarray(CFG.origin)
    c = np.stack([np.stack([x0[0] + (gx + a) * CFG.resolution, x0[1] + (gy + b) * CFG.resolution,
                            ground[gx + a, gy + b]], -1) for a, b in ((0, 0), (n, 0), (n, n), (0, n))], 1)
    free = f.grid[gx + 2, gy + 2] == 0
    quads(c, np.where(free[:, None], ROAD, (44, 40, 38)))

    state = v.state
    idx = np.argwhere(state == v.OCCUPIED)
    height = x0[2] + (idx[:, 2] + 0.5) * CFG.resolution - ground[idx[:, 0], idx[:, 1]]
    base = cv2.applyColorMap(np.clip(60 + height / clearance * 170, 0, 255).astype(np.uint8)
                             .reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3).astype(float)
    base[height > clearance] = OVER
    lo = x0 + idx * CFG.resolution
    faces, colours = [], []
    cube = np.array([[[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]],    # top
                     [[0, 0, 0], [0, 1, 0], [0, 1, 1], [0, 0, 1]],    # facing the back
                     [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]],    # right side
                     [[0, 1, 0], [1, 1, 0], [1, 1, 1], [0, 1, 1]]])   # left side
    for k, shade in enumerate((1.0, 0.75, 0.55, 0.55)):
        use = np.ones(len(lo), bool)
        if k > 1:
            use = (lo[:, 1] > eye[1]) if k == 2 else (lo[:, 1] < eye[1])
        faces.append(lo[use][:, None] + cube[k] * CFG.resolution)
        colours.append(base[use] * shade)
    quads(np.concatenate(faces), np.concatenate(colours))
    return img, project


def grid_view(f, size, view=((-8, 40), (-24, 24))):
    """Top-down: forward is up, left is left."""
    img = np.full((*CFG.shape[:2], 3), (44, 40, 38), np.uint8)
    img[f.grid == 0] = ROAD
    img[(f.grid == 0) & ~np.isnan(f.overhead)] = OVER
    img[f.grid == 100] = OBST
    img[(f.grid == 100) & (f.source == 2)] = MEM
    (xa, xb), (ya, yb) = view
    a, b = (int((x - CFG.x_min) / CFG.resolution) for x in (xa, xb))
    c, d = (int((y - CFG.y_min) / CFG.resolution) for y in (ya, yb))
    img = cv2.resize(img[a:b, c:d][::-1, ::-1], (size, size), interpolation=cv2.INTER_NEAREST)

    def at(p):
        return int((yb - p[1]) / (yb - ya) * size), int((xb - p[0]) / (xb - xa) * size)
    return img, at


def car(img, at, box):
    cv2.rectangle(img, at((box[2], box[3])), at((box[0], box[1])), INK, -1)


def chip(img, items, x, y):
    out = []
    for colour, s in items:
        cv2.rectangle(img, (x, y), (x + 16, y + 16), colour, -1)
        out.append((x + 23, y - 2, s, 16, INK, False))
        x += 35 + int(9.6 * len(s))
    return out


def carla_frame(path):
    f = load(path)
    img = np.full((H, W, 3), BG, np.uint8)
    cam, depth = f.camera('front'), f.depth
    front, err = f.image('front').copy(), f.image('front').copy()
    u, v = np.meshgrid(np.arange(2, 800, 4), np.arange(2, 600, 4))
    u, v = u.ravel() + 0.5, v.ravel() + 0.5

    def truth(u, v, ray):
        z = depth[v.astype(int), u.astype(int)]
        return cam.position + ray * (z / (ray @ cam.rotation[:, 2]))[:, None]
    ray = cam.ray(u, v)
    hits, t = f.volume.raytrace(cam.position, ray), truth(u, v, ray)
    shape = (150, 200)
    obst = hits.kind == Hit.OBSTACLE
    colour = np.where(obst[:, None], heat(hits.distance), ROAD).astype(np.uint8)
    blend(front, colour.reshape(*shape, 3), hits.hit.reshape(shape), 0.45)
    inside = f.volume.voxel_index(t)[1] & (np.linalg.norm(t - cam.position, axis=1) < 40)
    e, long = np.linalg.norm(hits.point - t, axis=1), hits.distance > np.linalg.norm(
        t - cam.position, axis=1)
    kind = np.select([~hits.hit, e < 0.35, ~long], [3, 0, 1], 2)
    blend(err, np.array([GOOD, NEAR, FAR, NONE], np.uint8)[kind].reshape(*shape, 3),
          inside.reshape(shape), 0.55)
    ground, at_t = f.volume.ground, f.volume.voxel_index(t)[0]
    road = inside & (np.abs(t[:, 2] - ground[at_t[:, 0], at_t[:, 1]]) < 0.15)
    share = [100 * float((kind[m] == 0).mean()) if m.any() else np.nan
             for m in (road, inside & ~road)]

    grid, at = grid_view(f, 460)
    car(grid, at, EGO)
    scene, project = view3d(f, 1100, 540, (-13, 0, 10), (12, 0, 0), CFG.clearance_height)
    uv, _ = project(np.array([[[EGO[0], EGO[1], .2], [EGO[2], EGO[1], .2],
                              [EGO[2], EGO[3], .2], [EGO[0], EGO[3], .2]]]))
    cv2.fillConvexPoly(scene, uv[0].astype(np.int32), INK)
    pu, pv = (np.array(a) + 0.5 for a in zip(*PROBES))
    pr = cam.ray(pu, pv)
    ph, pt = f.volume.raytrace(cam.position, pr), truth(pu, pv, pr)
    pin = f.volume.voxel_index(pt)[1]
    y0, items = 742, []
    for k, (a, b) in enumerate(PROBES):
        cv2.circle(front, (a, b), 13, INK, -1)
        cv2.circle(front, (a, b), 13, (0, 0, 0), 2)
        items.append((10 + a - 5, 52 + b - 10, str(k + 1), 16, (0, 0, 0), True))
        row = y0 + 34 + k * 27
        p, q = ph.point[k], pt[k]
        ok, far = bool(ph.hit[k]), not pin[k]
        if ok:
            x, y = at(p)
            if 0 <= x < 460 and 0 <= y < 460:
                cv2.circle(grid, (x, y), 9, INK, -1)
                cv2.circle(grid, (x, y), 9, (0, 0, 0), 1)
                cv2.putText(grid, str(k + 1), (x - 5, y + 5), 0, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
        items += [(20, row, f'{k + 1}', 17, INK, True),
                  (60, row, f'({a}, {b})', 17, INK, False),
                  (185, row, 'no answer' if not ok else
                   f'({p[0]:5.1f}, {p[1]:5.1f}, {p[2]:4.1f})', 17, INK, False),
                  (405, row, 'outside the volume / sky' if far else
                   f'({q[0]:5.1f}, {q[1]:5.1f}, {q[2]:4.1f})', 17, DIM, False)]
        if ok and not far:
            d = np.linalg.norm(p - q)
            items.append((655, row, f'{100 * d:.0f} cm' if d < 1 else f'{d:.1f} m', 17,
                          GOOD if d < 0.35 else NEAR, True))
    img[52:652, 10:810] = front
    img[52:592, 815:1915] = scene
    img[612:1072, 815:1275] = grid
    img[640:1072, 1283:1859] = cv2.resize(err, (576, 432), interpolation=cv2.INTER_AREA)
    items += [
        (12, 12, '1  Camera, coloured by voxel_3d (red = near, blue = far, dark green = road)',
         18, INK, True),
        (820, 12, '2  The voxels in 3D (live node output)', 18, INK, True),
        (815, 593, '3  Top-down grid', 17, INK, True),
        (1283, 593, '4  Checked against CARLA\'s true depth, up to 40 m', 17, INK, True),
        (12, 684, 'Six fixed pixels turned into 3D (metres from the car: forward, left, up)', 18,
         INK, True),
        (20, y0, '#', 15, DIM, False), (60, y0, 'pixel', 15, DIM, False),
        (185, y0, 'voxel_3d says', 15, DIM, False), (405, y0, 'CARLA truth', 15, DIM, False),
        (655, y0, 'error', 15, DIM, False),
        (12, 952, f'This frame, pixels within 35 cm of the truth:   road {share[0]:.0f}%     '
         f'everything else {share[1]:.0f}%', 17, INK, False)]
    items += chip(img, ((ROAD, 'drivable'), (OBST, 'obstacle'), (MEM, 'remembered')), 12, 988)
    items += chip(img, ((OVER, 'overhead, car fits under'), ((44, 40, 38), 'unknown')), 12, 1012)
    items += chip(img, ((GOOD, 'within 35 cm'), (NEAR, 'too near'), (FAR, 'too far'),
                        (NONE, 'no answer')), 1283, 619)
    texts(img, items)
    return img


def robot_frame(path):
    f = load(path)
    img = np.full((H, W, 3), BG, np.uint8)
    zed = 'lidar_front' in f.d
    errors, items = [], []
    names = {'left': 'Left', 'front': 'Front', 'right': 'Right', 'back': 'Rear'}
    for k, n in enumerate(names):
        cam, im = f.camera(n, **SIZE), f.image(n).copy()
        u, v = np.meshgrid(np.arange(3, 960, 6), np.arange(3, 600, 6))
        h = f.volume.raytrace(cam.position, cam.ray(u.ravel() + 0.5, v.ravel() + 0.5))
        c = np.where((h.kind == Hit.OBSTACLE)[:, None], heat(h.distance, 20), ROAD)
        blend(im, c.astype(np.uint8).reshape(*u.shape, 3), h.hit.reshape(u.shape), 0.42)
        pts = seen_by(f, n)
        pts = pts[f.volume.voxel_index(pts)[1] & (pts[:, 2] < CFG.clearance_height)]
        i, uv = visible(cam, pts)
        r = f.volume.raytrace(cam.position, cam.ray(uv[:, 0], uv[:, 1]))
        e = np.where(r.hit, np.linalg.norm(r.point - pts[i], axis=1), np.inf)
        errors.append(e)
        img[44:344, 480 * k:480 * k + 478] = cv2.resize(im, (478, 300),
                                                        interpolation=cv2.INTER_AREA)
        items += [(480 * k + 8, 14, names[n], 18, INK, True),
                  (480 * k + 90, 16, f'{100 * (e < 0.35).mean():.0f}% within 35 cm, '
                   f'middle error {100 * np.median(e):.0f} cm', 15, DIM, False)]
    e = np.concatenate(errors)
    scene, project = view3d(f, 1200, 660, (-8, 0, 7), (7, 0, 0), ROBOT_CLEARANCE)
    uv, _ = project(np.array([[[-.3, -.5, .3], [1.2, -.5, .3], [1.2, .5, .3], [-.3, .5, .3]]]))
    cv2.fillConvexPoly(scene, uv[0].astype(np.int32), INK)
    grid, at = grid_view(f, 560, ((-12, 24), (-18, 18)))
    car(grid, at, (-0.3, -0.5, 1.2, 0.5))
    img[384:1044, 10:1210] = scene
    img[384:944, 1280:1840] = grid
    items += [(12, 354, 'The voxels in 3D (live node output)', 18, INK, True),
              (1280, 354, 'Top-down grid', 18, INK, True),
              (1280, 990, f'This frame, against the {"depth" if zed else "LiDAR"} points each camera sees:', 17, INK, True),
              (1280, 1016, f'{100 * (e < 0.35).mean():.0f}% within 35 cm, middle error '
               f'{100 * np.median(e):.0f} cm ({len(e):,} points)', 17, INK, False),
              (12, 1050, 'Cameras: red = near, blue = 20 m, dark green = ground. '
               f'Played at {"3x" if zed else "quarter"} speed.', 16, DIM, False)]
    last = (OVER, 'overhead, robot fits under') if zed else (MEM, 'remembered')
    items += chip(img, ((ROAD, 'drivable'), (OBST, 'obstacle'), last), 1280, 952)
    texts(img, items)
    return img


def load(path):
    if not _buf:
        _buf.append(VoxelVolume(CFG))
    return Frame(path, _buf[0])


def card(lines):
    """lines: [text, size, bold] centred in the height."""
    img = np.full((H, W, 3), BG, np.uint8)
    y, items = (H - sum(int(s * 1.7) for _, s, _ in lines)) // 2, []
    for s, size, bold in lines:
        items.append((180, y, s, size, INK if bold else DIM, bold))
        y += int(size * 1.7)
    texts(img, items)
    return img


if __name__ == '__main__':
    mode, out, cards, runs = sys.argv[1], sys.argv[2], json.load(open(sys.argv[3])), sys.argv[4:]
    # Scans come at 10 Hz, or 1.67 Hz for a ZED trip
    fps, repeat = 10, {'carla': 1, 'robot': 4, 'trip': 2}[mode]
    draw = carla_frame if mode == 'carla' else robot_frame
    cv2.setNumThreads(1)
    ff = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s',
         f'{W}x{H}', '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-crf', '24', '-pix_fmt',
         'yuv420p', '-movflags', '+faststart', out], stdin=subprocess.PIPE)

    def show(name):
        for c in cards.get(name, []):
            for _ in range(int(c['seconds'] * fps)):
                ff.stdin.write(card(c['lines']).tobytes())
    show('intro')
    with Pool(16) as pool:
        for k, run in enumerate(runs):
            show(f'run{k + 1}')
            for img in pool.imap(draw, paths(run), chunksize=2):
                for _ in range(repeat):
                    ff.stdin.write(img.tobytes())
    show('outro')
    ff.stdin.close()
    sys.exit(ff.wait())
