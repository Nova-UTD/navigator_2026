# Package:   voxel_3d
# Filename:  test_voxel_3d.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
import json
import math
from pathlib import Path
import re

import numpy as np
import pytest
from scene import cameras, LIDAR, pose_at, scan, to_base

from voxel_3d.core import (Camera, Config, flatten, Height, Hit, lift, Pipeline, Visibility, VoxelMemory,
                           VoxelVolume)

CFG = Config()
CAMS = cameras()
FRONT = CAMS['front']
# A tree beside the road: trunk at y = 4.5 to 5, branches across our lane 3.4 m up.
TRUNK = (10.0, 4.5, 0.0, 10.5, 5.0, 3.4)
BRANCHES = (8.0, -3.0, 3.4, 13.0, 5.0, 5.0)


def volume(boxes=(), cfg=CFG, **kw):
    v = VoxelVolume(cfg)
    v.build(*scan(boxes, **kw), LIDAR)
    return v


def cells(v, x0, x1, y0, y1):
    """Slices of the grid cells whose centres are inside the area."""
    c = v.cfg
    return (slice(math.ceil((x0 - c.x_min) / c.resolution), int((x1 - c.x_min) / c.resolution)),
            slice(math.ceil((y0 - c.y_min) / c.resolution), int((y1 - c.y_min) / c.resolution)))


# ---- pixels, 3D points and the ground ----

@pytest.mark.parametrize('slope', [0.0, 0.05, -0.04])
def test_round_trip_is_within_10_cm_out_to_40_m(slope):
    v = volume(slope=slope)
    x, y = (a.ravel() for a in np.meshgrid(np.arange(5.1, 39.5, 1.3), np.arange(-20, 20, 1.7)))
    p = np.column_stack([x, y, slope * x])
    uv = FRONT.project(p)
    seen = ~np.isnan(uv[:, 0])
    assert seen.sum() > 200 and x[seen].max() > 38
    hits = v.pixel_to_3d(uv[seen, 0], uv[seen, 1], FRONT)
    assert np.all(hits.kind == Hit.GROUND)
    assert np.linalg.norm(hits.point - p[seen], axis=1).max() < 0.1


def test_every_camera_round_trips():
    v = volume()
    for name, xy in {'front': (10, 0), 'left': (4, 9), 'right': (4, -9), 'back': (-12, 1)}.items():
        p = np.array([[*xy, 0.0]])
        uv = CAMS[name].project(p)
        assert not np.isnan(uv).any(), name
        np.testing.assert_allclose(v.pixel_to_3d(*uv[0], CAMS[name]).point, p, atol=0.02)


def test_project_rejects_points_behind_or_off_the_image():
    assert np.isnan(FRONT.project([[-5, 0, 1], [5, 40, 1], [5, 0, 30]])).all()


def test_ray_stops_at_a_pole_instead_of_the_ground_behind_it():
    pole = (7.8, -0.4, 0.0, 8.2, 0.1, 1.8)
    uv = FRONT.project([[14.0, -0.15, 0.0]])[0]
    assert volume().pixel_to_3d(*uv, FRONT).point[0, 0] == pytest.approx(14.0, abs=0.05)
    hit = volume([pole]).pixel_to_3d(*uv, FRONT)
    assert hit.kind[0] == Hit.OBSTACLE
    assert hit.point[0, 0] == pytest.approx(7.8, abs=0.21)


def test_sky_is_not_reported_as_a_hit():
    hit = volume().pixel_to_3d(400, 5, FRONT)
    assert hit.kind[0] == Hit.LEFT_VOLUME and not hit.hit[0] and np.isnan(hit.point).all()


@pytest.mark.parametrize('whole_voxels', [True, False])
def test_ray_matches_brute_force(whole_voxels):
    rng = np.random.default_rng(1)
    cfg = Config(gap_fill_max=0, x_min=0, x_max=6, y_min=0, y_max=6, z_min=-1, z_max=5,
                 default_ground_z=-0.9)
    v = VoxelVolume(cfg)
    v.build([], rng.uniform([0, 0, 0], [6, 6, 5], (3000, 3)), (3, 3, 2))
    if whole_voxels:
        v.load(v.state, v.ground, v.ground_measured)
    occ, boxes = v.state == v.OCCUPIED, np.zeros((*cfg.shape, 6))
    boxes[occ] = v.boxes / 255
    o = np.array([3.03, 2.97, 2.51])
    d = rng.normal(size=(300, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    hits = v.raytrace(o, d, 20.0)
    t = np.arange(0, 10, 0.001)
    checked = 0
    for k in range(len(d)):
        i, ok = v.voxel_index(o + t[:, None] * d[k])
        end = len(t) if ok.all() else np.argmin(ok)
        i = i[:end]
        part = (o + t[:end, None] * d[k] - cfg.origin) / cfg.resolution - i
        b = boxes[tuple(i.T)]
        s = np.flatnonzero(occ[tuple(i.T)] & (part >= b[:, :3]).all(1) & (part <= b[:, 3:]).all(1))
        if hits.kind[k] == Hit.OBSTACLE and len(s):
            # Sampling can step over a clipped corner, so it may only be later, never earlier.
            assert hits.distance[k] <= t[s[0]] + 1e-6
            checked += abs(hits.distance[k] - t[s[0]]) < 0.002
        elif len(s):
            assert hits.kind[k] == Hit.GROUND
    assert checked > 30


def test_visibility():
    wall = (8.0, -2.0, 0.0, 8.4, 2.0, 2.5)
    behind, high = [15.0, -0.15, 1.0], [30.0, 0.0, 7.5]  # `high` is a traffic light
    p = [behind, high, [-5.0, 0.0, 1.0]]
    assert list(volume().visibility(p, FRONT)) == [
        Visibility.VISIBLE, Visibility.UNKNOWN, Visibility.NOT_IN_IMAGE]
    assert volume([wall]).visibility([behind], FRONT)[0] == Visibility.HIDDEN
    # An object isn't hidden by its own front face.
    assert volume([wall]).visibility([[8.2, 0, 1.0]], FRONT)[0] == Visibility.VISIBLE


def test_cached_tables_match_the_exact_projection():
    np.testing.assert_allclose(FRONT.pixel_rays[414, 263], FRONT.ray(263, 414)[0], atol=1e-6)
    table = FRONT.voxel_pixels(CFG)
    assert table is FRONT.voxel_pixels(CFG)
    i = np.array([150, 160, 12])
    uv = FRONT.project([CFG.origin + (i + 0.5) * CFG.resolution])[0]
    assert tuple(table[tuple(i)]) == tuple(uv.astype(int))
    assert (table[0] == -1).all()  # behind the front camera


def test_gaps_between_far_hits_are_closed_but_open_space_is_not():
    # Two hits 0.6 m apart at 20 m, with two unknown voxels between them
    pair = [[20.1, 0.1, 1.1], [20.1, 0.7, 1.1]]
    between = [[20.1, 0.3, 1.1]]

    def state(points, cfg=CFG):
        v = VoxelVolume(cfg)
        v.build([], points, LIDAR)
        return v, v.state[tuple(v.voxel_index(between)[0][0])]
    v, s = state(pair)
    assert s == v.INFERRED
    hit = v.raytrace(LIDAR, np.array(between) - LIDAR)
    assert hit.kind[0] == Hit.OBSTACLE and hit.distance[0] == pytest.approx(20, abs=0.3)
    assert len(v.thinned_cloud()) == 2, 'only measured points go to other nodes'
    # A beam that went through the gap proves it's open.
    v, s = state(pair + [(LIDAR + 1.5 * (np.array(between[0]) - LIDAR)).tolist()])
    assert s == v.FREE
    assert state(pair, Config(gap_fill_angle=0.0))[1] == v.UNKNOWN
    # Close to the car the beams are dense, so a gap there is real.
    v = VoxelVolume(CFG)
    v.build([], [[4.1, 0.1, 1.1], [4.1, 0.7, 1.1]], LIDAR)
    assert not (v.state == v.INFERRED).any()


def test_rays_pass_beside_a_close_object():
    # A wall 1 m away ends at y = 0.05, but its last voxel goes on to y = 0.2.
    y, z = np.meshgrid(np.arange(-0.6, 0.05, 0.01), np.arange(0.4, 1.9, 0.01))
    wall = np.column_stack([np.full(y.size, 1.1), y.ravel(), z.ravel()])
    v = VoxelVolume(CFG)
    v.build([], wall, LIDAR)
    eye = np.array([0.0, 0.0, 1.2])
    hits = v.raytrace(eye, np.array([[1.1, 0.0, 0.0], [1.1, 0.12, 0.0]]))
    assert hits.kind[0] == Hit.OBSTACLE and hits.distance[0] == pytest.approx(1.1, abs=0.03)
    assert not hits.hit[1]


def test_floor_beside_a_wall_is_not_an_obstacle():
    # As the ground filter sends it: the whole 0.4 m strip along the wall counts as obstacle.
    x, y = np.meshgrid(np.arange(2, 12, 0.05), np.arange(-4, 4, 0.05))
    floor = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 0.02)])
    strip = floor[:, 0] > 9.55
    y, z = np.meshgrid(np.arange(-4, 4, 0.05), np.arange(0.05, 2, 0.05))
    wall = np.column_stack([np.full(y.size, 9.9), y.ravel(), z.ravel()])
    v = VoxelVolume(CFG)
    v.build(floor[~strip], np.concatenate([floor[strip & (floor[:, 0] < 9.85)], wall]), LIDAR)
    beside, at_wall = v.voxel_index([[9.7, 0.1, 0.02], [9.9, 0.1, 0.02]])[0]
    assert v.state[tuple(beside)] != v.OCCUPIED and v.ground_measured[tuple(beside[:2])]
    assert v.state[tuple(at_wall)] == v.OCCUPIED, 'the foot of the wall stays'
    eye = np.array([0.0, 0.1, 1.5])  # the second pixel is floor in the wall's own column
    hits = v.raytrace(eye, np.array([[9.7, 0.1, 0.02], [9.82, 0.1, 0.02], [9.9, 0.1, 0.1]]) - eye)
    assert list(hits.kind) == [Hit.GROUND, Hit.GROUND, Hit.OBSTACLE]
    assert flatten(v).grid[tuple(beside[:2])] == 0


def test_a_low_box_stays_an_obstacle():
    x, y = np.meshgrid(np.arange(2, 12, 0.05), np.arange(-4, 4, 0.05))
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    y, z = np.meshgrid(np.arange(-0.2, 0.2, 0.02), np.arange(0, 0.25, 0.02))
    box = np.column_stack([np.full(y.size, 6.1), y.ravel(), z.ravel()])
    v = VoxelVolume(CFG)
    v.build(floor, box, LIDAR)
    assert flatten(v).grid[tuple(v.voxel_index([[6.1, 0.1, 0.1]])[0][0, :2])] == 100


# ---- the tree over the road ----

def test_tree_branches_over_the_road_do_not_block_it():
    boxes = [TRUNK, BRANCHES]
    v = volume(boxes)
    obstacles = scan(boxes)[1]
    lane = cells(v, 5.0, 16.0, -1.5, 1.5)

    # The old way: any high point marks its cell, whatever is underneath.
    old = np.zeros(CFG.shape[:2], bool)
    i, ok = v.voxel_index(obstacles)
    old[i[ok, 0], i[ok, 1]] = True
    assert old[lane].any(), 'the LiDAR must hit the branches, or this test proves nothing'

    flat = flatten(v)
    assert (flat.grid[lane] != 100).all()
    assert (flat.grid[lane] == 0).mean() > 0.9  # known to be free, not just unknown
    assert np.nanmin(flat.overhead[lane]) == pytest.approx(3.4, abs=0.05)
    assert (flat.grid[cells(v, 9.8, 10.8, 4.4, 5.2)] == 100).any(), 'the trunk still blocks'


def test_low_branch_still_blocks():
    v = volume([(8.0, -3.0, 1.9, 13.0, 5.0, 3.5)])
    flat = flatten(v)
    lane = cells(v, 7.8, 13.0, -1.5, 1.5)
    assert (flat.grid[lane] == 100).any()
    # Beams are about 0.18 m apart here, so the lowest hit can be that far above the real edge.
    assert 1.89 < np.nanmin(flat.bottom[lane]) < 1.9 + 0.2


@pytest.mark.parametrize('slope', [0.08, -0.06])
def test_clearance_is_measured_from_the_sloped_road(slope):
    ground_z = slope * 15
    for height, blocked in ((3.2, False), (1.7, True)):
        z = ground_z + height
        v = volume([(14.5, -2.0, z, 15.5, 2.0, z + 0.4)], slope=slope)
        grid = flatten(v).grid[cells(v, 14.0, 16.0, -1.5, 1.5)]
        assert (grid == 100).any() == blocked


def test_ground_points_under_a_tree_are_not_obstacles():
    # The ground filter passes the road through as "nonground" when a branch shares its cell.
    ground, _ = scan()
    under = (ground[:, 0] > 5) & (ground[:, 0] < 15) & (np.abs(ground[:, 1]) < 2)
    v = VoxelVolume(CFG)
    v.build(ground[~under], ground[under], LIDAR)
    assert (flatten(v).grid != 100).all()


def test_curb_is_an_obstacle_and_unseen_space_is_unknown():
    curb = (3.0, 3.0, 0.0, 12.0, 3.4, 0.2)
    wall = (10.0, -6.0, 0.0, 10.3, -2.0, 3.0)
    v = volume([curb, wall])
    grid = flatten(v).grid
    assert (grid[cells(v, 4.0, 8.0, 2.9, 3.5)] == 100).any()
    assert (grid[cells(v, 11.0, 14.0, -5.0, -3.5)] == -1).all()  # behind the wall
    assert (grid[cells(v, 4.0, 9.0, -4.0, -2.5)] == 0).mean() > 0.9  # in front of it


def test_occupancy_grid_order_is_row_y_column_x():
    v = VoxelVolume(CFG)
    v.build([], [[10.1, 2.1, 1.0]], LIDAR)
    data = flatten(v).occupancy_grid_data()
    assert list(np.flatnonzero(data == 100)) == [160 * 300 + 150]


# ---- 2D -> 3D ----

def test_lift_says_how_each_height_is_known():
    v = volume([TRUNK, BRANCHES], slope=0.0)
    flat = flatten(v)
    set_cells = np.zeros(CFG.shape[:2], bool)
    trunk = tuple(np.argwhere(flat.grid == 100)[0])
    leaf = tuple(np.argwhere((flat.grid == 0) & ~np.isnan(flat.overhead))[0])
    empty = tuple(np.argwhere((flat.grid == -1) & np.isnan(flat.overhead))[0])
    for c in (trunk, leaf, empty):
        set_cells[c] = True
    out = lift(set_cells, v, flat)
    assert [out.height[c] for c in (trunk, leaf, empty)] == [
        Height.MEASURED, Height.OVERHEAD, Height.ASSUMED]
    assert out.bottom[leaf] > 3.0
    assert (out.height > 0).sum() == 3


def test_lift_surface_follows_the_road():
    v = volume(slope=0.05)
    area = np.zeros(CFG.shape[:2], bool)
    area[cells(v, 5, 30, -2, 2)] = True
    out = lift(area, v, flatten(v), surface=True)
    ix, iy = np.nonzero(area)
    x = CFG.x_min + (ix + 0.5) * CFG.resolution
    np.testing.assert_allclose(out.bottom[ix, iy], 0.05 * x, atol=0.02)


# ---- memory ----

def drive(boxes_at, frames, cfg=CFG, step=0.5, yaw=0.0):
    """Drive forward at 10 Hz. boxes_at(k) gives the world boxes for frame k."""
    v, m = VoxelVolume(cfg), VoxelMemory(cfg)
    for k in range(frames):
        pose = pose_at(k * step, yaw=yaw)
        v.build(*scan([to_base(b, pose) for b in boxes_at(k)], azimuths=900), LIDAR)
        m.update(v, pose, k * 0.1)
    return v, m, pose, (frames - 1) * 0.1


def test_hidden_obstacle_is_remembered_in_the_right_place_then_forgotten():
    post = (20.0, 1.0, 0.0, 20.4, 1.4, 1.5)
    truck = (12.0, -2.0, 0.0, 12.4, 3.0, 3.0)  # hides the post from frame 5
    v, m, pose, now = drive(lambda k: [post] + ([truck] if k >= 5 else []), 10)
    x = 20.0 - pose[0, 3]
    at_post = cells(v, x - 0.3, x + 0.7, 0.8, 1.6)
    assert not (flatten(v).grid[at_post] == 100).any(), 'the post must really be hidden'
    flat = flatten(v, m.remembered(pose, now)[0])
    assert (flat.grid[at_post] == 100).any() and (flat.source[at_post] == 2).any()
    later = flatten(v, m.remembered(pose, now + CFG.memory_s)[0])
    assert not (later.grid[at_post] == 100).any()


def test_walking_pedestrian_leaves_no_trail():
    def person(k):
        y = -4 + 0.15 * k
        return [(10.0, y, 0.0, 10.4, y + 0.5, 1.7)]
    v, m, pose, now = drive(person, 30, step=0.0)
    grid = flatten(v, m.remembered(pose, now)[0]).grid
    y = person(29)[0][1]
    assert (grid[cells(v, 9.6, 10.8, y - 0.2, y + 0.7)] == 100).any()
    # 4 frames behind at most: 3 misses plus the voxel next to them.
    assert not (grid[cells(v, 9.6, 10.8, -4.5, y - 1.0)] == 100).any()


def test_remembered_branches_do_not_block_the_road():
    v, m, pose, now = drive(lambda k: [BRANCHES], 25)
    pts, _ = m.remembered(pose, now)
    assert len(pts), 'the branches are above the LiDAR view by now, so memory must hold them'
    assert not (flatten(v, pts).grid[cells(v, -4, 10, -1.5, 1.5)] == 100).any()


def test_visible_static_obstacle_is_not_cleared_while_driving():
    wall = (25.0, -3.0, 0.0, 25.3, 3.0, 2.0)
    v, m, pose, now = drive(lambda k: [wall], 25, step=0.37)
    x = 25.0 - pose[0, 3]
    flat = flatten(v, m.remembered(pose, now)[0])
    assert (flat.grid[cells(v, x - 0.3, x + 0.5, -2.5, 2.5)] == 100).any(axis=0).mean() > 0.95


def test_memory_resets_when_time_goes_back_and_can_be_disabled():
    v = volume([TRUNK])
    m = VoxelMemory(CFG)
    m.update(v, np.eye(4), 100.0)
    m.update(volume(), np.eye(4), 1.0)
    assert len(m) == 0
    off = VoxelMemory(Config(memory_enabled=False))
    off.update(v, np.eye(4), 0.0)
    assert len(off) == 0


# ---- whole pipeline ----

def test_pipeline_forgets_after_a_pose_jump_and_works_without_a_pose():
    ground, obstacles = scan([TRUNK])
    p = Pipeline(CFG)
    p.step(ground, obstacles, LIDAR, pose_at(0), 0.0)
    out = p.step(*scan(), LIDAR, pose_at(1.0), 0.1)
    assert len(out.remembered)
    out = p.step(*scan(), LIDAR, pose_at(60.0), 0.2)
    assert not len(out.remembered)
    out = p.step(ground, obstacles, LIDAR, None, 0.3)
    assert (out.flat.grid == 100).any() and not len(out.remembered)


def test_loaded_volume_answers_like_the_original():
    v = volume([TRUNK, BRANCHES], slope=0.03)
    copy = VoxelVolume(CFG)
    copy.load(v.state, v.ground, v.ground_measured, boxes=v.boxes)
    with pytest.raises(ValueError):
        copy.load(v.state, v.ground, v.ground_measured, boxes=v.boxes[1:])
    u, w = np.meshgrid(np.arange(0, 800, 9), np.arange(0, 600, 9))
    a, b = (x.pixel_to_3d(u.ravel(), w.ravel(), FRONT) for x in (v, copy))
    for left, right in zip(a, b):
        np.testing.assert_array_equal(left, right)


# ---- robustness ----

def test_empty_and_bad_input():
    v = VoxelVolume(CFG)
    v.build([], [], LIDAR)
    assert (flatten(v).grid == -1).all() and len(v.thinned_cloud()) == 0
    v.build([], [[np.nan, 0, 0], [np.inf, 0, 0], [1e9, 0, 0], [5, 0, 1]], LIDAR)
    assert len(v.thinned_cloud()) == 1
    assert not v.raytrace([0, 0, 1], [[0, 0, 0], [np.nan, 0, 1]]).hit.any()
    with pytest.raises(ValueError):
        v.build(np.zeros((4, 2)), [], LIDAR)


def test_nothing_carries_over_between_frames():
    v = volume([TRUNK, BRANCHES])
    v.build(*scan(), LIDAR)
    fresh = volume()
    np.testing.assert_array_equal(v.state, fresh.state)
    np.testing.assert_array_equal(v.ground, fresh.ground)


def test_thinned_cloud_averages_each_voxel():
    v = VoxelVolume(CFG)
    v.build([], [[5.02, 0.02, 1.02], [5.12, 0.12, 1.12], [9.1, 0.1, 1.1]], LIDAR)
    cloud = v.thinned_cloud()
    np.testing.assert_allclose(cloud[np.argsort(cloud[:, 0])],
                               [[5.07, 0.07, 1.07], [9.1, 0.1, 1.1]], atol=1e-5)


def test_params_file_matches_the_config_defaults():
    text = (Path(__file__).parents[1] / 'config/params.yaml').read_text()
    params = {k: json.loads(v) for k, v in re.findall(r'^    (\w+): +([\w.-]+)', text, re.M)}
    assert Config.from_dict(params) == CFG
    assert set(params) == set(Config.__dataclass_fields__)
    with pytest.raises(ValueError):
        Config.from_dict({'resolutoin': 0.2})


def test_core_has_no_ros_imports():
    for f in (Path(__file__).parents[1] / 'voxel_3d/core').glob('*.py'):
        assert not any(w in f.read_text() for w in ('rclpy', '_msgs.msg')), f


def test_camera_rejects_a_bad_pose():
    with pytest.raises(ValueError):
        Camera(np.eye(3), np.eye(4) * 2, 10, 10)
