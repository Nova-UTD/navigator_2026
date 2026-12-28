#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  record_bag.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Saves voxel_3d's live output while a robot rosbag plays."""
from collections import deque
import json
from pathlib import Path
import sys
import time

import cv2
from navigator_msgs.msg import HeightGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from diagnostic_msgs.msg import DiagnosticStatus

from voxel_3d.ros import convert
from voxel_3d.ros.client import VoxelClient

ZED = {'front': 'front', 'right': 'right', 'back': 'rear', 'left': 'left'}


class Recorder(Node):
    def __init__(self, out):
        super().__init__('voxel_recorder', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.out, self.saved, self.parts, self.work = Path(out), 0, {}, []
        self.out.mkdir(parents=True, exist_ok=True)
        self.images = {n: deque(maxlen=40) for n in ZED}
        self.last = time.time()
        self.voxels = VoxelClient(self, {n: f'/zed_{z}/zed_node/rgb/color/rect/camera_info'
                                         for n, z in ZED.items()}, on_volume=self.on_volume)
        for n, z in ZED.items():
            self.create_subscription(Image, f'/zed_{z}/zed_node/rgb/color/rect/image',
                                     lambda m, n=n: self.on_image(n, m), qos_profile_sensor_data)
        self.create_subscription(HeightGrid, '/perception/voxels/heights', self.on_heights, 5)
        self.create_subscription(PointCloud2, '/lidar', lambda m: self.add(
            m.header, 'lidar', convert.cloud_to_xyz(m)), 5)
        self.create_subscription(DiagnosticStatus, '/system/heartbeat', self.on_beat, 5)

    def on_beat(self, m):
        if m.name == 'voxel_3d' and len(m.values) == 3:
            self.work.append({v.key: float(v.value) for v in m.values})

    def on_image(self, n, m):
        self.images[n].append((convert.stamp_to_sec(m.header.stamp), np.frombuffer(
            m.data, np.uint8).reshape(m.height, m.width, 4)[:, :, :3].copy()))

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
        self.last = time.time()
        t = convert.stamp_to_sec(header.stamp)
        self.parts.setdefault(t, {})[name] = value
        if len(self.parts[t]) == 3:
            self.save(t, self.parts.pop(t))

    def save(self, t, p):
        extra = {}
        for n in ZED:
            c, why = self.voxels.camera(n)
            if c is None or not self.images[n]:
                print('skip', n, why, flush=True)
                return
            stamp, im = min(self.images[n], key=lambda x: abs(x[0] - t))
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = c.rotation, c.position
            extra.update({f'k_{n}': c.k, f'pose_{n}': pose, f'dt_{n}': stamp - t, n: cv2.imencode(
                '.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 95])[1]})
        try:
            tf = self.voxels._cameras._tf.lookup_transform('base_link', 'os_lidar', rclpy.time.Time())
        except Exception as e:
            print('skip', e, flush=True)
            return
        origin = convert.transform_to_matrix(tf.transform)[:3, 3]
        np.savez(self.out / f'{self.saved:05d}.npz', t=t, lidar_origin=origin, pose=np.eye(4), lidar=p['lidar'],
                 **extra, **p['volume'], **p['heights'])
        self.saved += 1


rclpy.init()
node = Recorder(sys.argv[1])
start = time.time()
while time.time() - node.last < (8 if node.saved else 40) and time.time() - start < float(sys.argv[2]):
    rclpy.spin_once(node, timeout_sec=0.2)
(node.out / 'report.json').write_text(json.dumps({'saved': node.saved, 'work': node.work}))
print('saved', node.saved, 'work_ms', [w['work_ms'] for w in node.work][-12:],
      'without pose', node.work[-1]['frames_without_pose'] if node.work else None)
