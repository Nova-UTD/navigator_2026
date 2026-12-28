# Package:   voxel_3d
# Filename:  viz.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""RViz cubes: obstacles by height, remembered ones, and things overhead."""
from geometry_msgs.msg import Point
import numpy as np
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def _cubes(points, header, res, ns, colors, alpha):
    """One marker with a cube per point. Deletes the old one if there are no points."""
    m = Marker(header=header, ns=ns, id=0, type=Marker.CUBE_LIST, action=Marker.ADD)
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = res * 0.95
    m.color.a = 1.0
    m.points = [Point(x=x, y=y, z=z) for x, y, z in points.tolist()]
    m.colors = [ColorRGBA(r=r, g=g, b=b, a=alpha) for r, g, b in colors.tolist()]
    if not m.points:
        m.action = Marker.DELETE
    return m


def height_colors(h, clearance):
    """Green (low) to red (at the clearance height), blue above it."""
    t = np.clip(h / clearance, 0, 1)
    rgb = np.column_stack([np.minimum(1, 2 * t), np.minimum(1, 2 - 2 * t), np.full(len(t), 0.1)])
    rgb[h > clearance] = 0.25, 0.55, 1.0
    return rgb


def markers(volume, remembered, header):
    """Two markers: what is seen in this scan, and what is only remembered."""
    cfg = volume.cfg

    def snap(p):
        """Put each cube on its voxel."""
        return np.asarray(cfg.origin) + (np.floor(
            (p - cfg.origin) / cfg.resolution) + 0.5) * cfg.resolution

    live = volume.thinned_cloud().astype(np.float64)
    idx, _ = volume.voxel_index(live)
    height = live[:, 2] - volume.ground[idx[:, 0], idx[:, 1]] if len(live) else np.empty(0)
    show = height >= cfg.obstacle_min_height
    old = np.asarray(remembered, np.float64)
    return MarkerArray(markers=[
        _cubes(snap(live[show]), header, cfg.resolution, 'seen',
               height_colors(height[show], cfg.clearance_height), 1.0),
        _cubes(snap(old), header, cfg.resolution, 'remembered',
               np.tile([0.75, 0.35, 1.0], (len(old), 1)), 0.45)])
