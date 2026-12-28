#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  record.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Saves voxel_3d's live output next to the camera images and CARLA's depth ground truth."""
import json
from pathlib import Path
import sys
import time

import cv2
from diagnostic_msgs.msg import DiagnosticStatus
from navigator_msgs.msg import HeightGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2

from voxel_3d.ros import convert
from voxel_3d.ros.client import VoxelClient


def image(msg):
    if msg.encoding == '32FC1':
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
    return a[:, :, ::-1] if msg.encoding.startswith('rgb') else a


class Recorder(Node):
    def __init__(self, out, seconds):
        super().__init__('voxel_recorder', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.out, self.parts, self.saved = Path(out), {}, 0
        self.out.mkdir(parents=True, exist_ok=True)
        self.end = time.time() + seconds
        self.work, self.raw_stamp, self.stamps, self.seen = [], None, [], {}
        self.voxels = VoxelClient(self, on_volume=self.on_volume)
        for name, topic in {'front': '/carla/hero/rgb_front/image',
                            'depth': '/carla/hero/rgb_front_depth/image',
                            'chase': '/carla/hero/rgb_overhead/image'}.items():
            self.create_subscription(Image, topic, lambda m, n=name: self.add(
                m.header, n, image(m).copy()), 5)
        self.create_subscription(HeightGrid, '/perception/voxels/heights', self.on_heights, 5)
        self.create_subscription(PointCloud2, '/carla/hero/lidar', self.on_raw, 5)
        self.create_subscription(PointCloud2, '/lidar', self.on_lidar, 5)
        self.create_subscription(DiagnosticStatus, '/system/heartbeat', self.on_beat, 5)

    def on_raw(self, m):
        self.raw_stamp = (convert.stamp_to_sec(m.header.stamp), m.width)

    def on_lidar(self, m):
        if self.raw_stamp:
            self.stamps.append((convert.stamp_to_sec(m.header.stamp), *self.raw_stamp, m.width))

    def on_beat(self, m):
        if m.name == 'voxel_3d':
            self.work.append({v.key: v.value for v in m.values})

    def on_heights(self, m):
        shape = (m.info.height, m.info.width)
        self.add(m.header, 'heights', {k: np.array(getattr(m, k)).reshape(shape) for k in (
            'occupancy', 'bottom', 'top', 'overhead', 'source')})

    def on_volume(self, client):
        v = client.volume
        self.add(client.header, 'volume', {'state': np.packbits(np.stack(
            [v.state == s for s in (v.OCCUPIED, v.FREE, v.INFERRED)])), 'boxes': v.boxes, 'ground': v.ground,
            'ground_measured': v.ground_measured})

    def add(self, header, name, value):
        t = round(convert.stamp_to_sec(header.stamp), 3)
        self.seen[name] = self.seen.get(name, 0) + 1
        self.parts.setdefault(t, {})[name] = value
        if len(self.parts[t]) == 5:
            self.save(t, self.parts.pop(t), header.stamp)
        for old in [k for k in self.parts if k < t - 3]:
            del self.parts[old]

    def save(self, t, p, stamp):
        cams = {}
        for n in ('front', 'right', 'back', 'left'):
            c, why = self.voxels.camera(n)
            if c is None:
                print('skip', why, flush=True)
                return
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = c.rotation, c.position
            cams[f'k_{n}'], cams[f'pose_{n}'] = c.k, pose
        try:
            pose = convert.transform_to_matrix(self.voxels._cameras._tf.lookup_transform(
                'map', 'base_link', Time.from_msg(stamp)).transform)
        except Exception:
            pose = np.full((4, 4), np.nan)
        np.savez(self.out / f'{self.saved:05d}.npz', t=t, pose=pose, **cams, **p['volume'],
                 depth_cm=np.clip(p['depth'] * 100 + 0.5, 0, 65535).astype(np.uint16), front=cv2.imencode(
                     '.jpg', p['front'], [cv2.IMWRITE_JPEG_QUALITY, 95])[1],
                 chase=cv2.imencode('.jpg', p['chase'], [cv2.IMWRITE_JPEG_QUALITY, 95])[1],
                 **p['heights'])
        self.saved += 1


rclpy.init()
node = Recorder(sys.argv[1], float(sys.argv[2]))
while time.time() < node.end:
    rclpy.spin_once(node, timeout_sec=0.2)
s = np.array(node.stamps)
report = {'saved': node.saved, 'received': node.seen, 'heartbeat': node.work[-1:] or None,
          'work_ms': [float(w['work_ms']) for w in node.work]}
if len(s):
    report['lidar_stamp_minus_true_stamp'] = {str(k): int(n) for k, n in zip(
        *np.unique(np.round(s[:, 0] - s[:, 1], 2), return_counts=True))}
    report['points_out_over_in'] = float(np.median(s[:, 3] / s[:, 2]))
(node.out / 'report.json').write_text(json.dumps(report, indent=1))
print(json.dumps(report)[:3000])
