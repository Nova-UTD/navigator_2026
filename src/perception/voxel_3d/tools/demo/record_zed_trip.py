#!/usr/bin/env python3
# Package:   voxel_3d
# Filename:  record_zed_trip.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""
record_zed_trip.py <out folder> <seconds>: runs bags that only hold the four ZED clouds.

Joins the newest cloud of each camera into /lidar, using the mounts saved in the bag, and saves
voxel_3d's live output. The cameras are not synchronised and these bags have no odometry, so the
clouds can be a few tenths of a second apart and are not corrected for motion.
"""
from collections import Counter
import json
from pathlib import Path
import sys
import time

import cv2
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from navigator_msgs.msg import HeightGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, PointCloud2
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
import yaml

from voxel_3d.ros import convert
from voxel_3d.ros.client import VoxelClient

ZED = {'front': 'front', 'right': 'right', 'back': 'rear', 'left': 'left'}
# Camera frame (x forward, y left) <- optical frame (z forward, x right)
FROM_OPTICAL = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
LINK_FROM_CLOUD = np.array([-0.01, 0.06, 0.016])  # zed_*_camera_link -> left_camera_frame, tf
ROBOT = Path(__file__).parents[2] / 'config/robot.yaml'
BODY = yaml.safe_load(ROBOT.read_text())['cloud_to_base']['ros__parameters']['body']
MAX_AGE = 0.8  # s


class Trip(Node):
    def __init__(self, out):
        super().__init__('zed_trip')
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.mount, self.k, self.cloud, self.parts = {}, {}, {}, {}
        self.saved, self.sent, self.work, self.last = 0, 0, [], time.time()
        self.skipped = Counter()
        self.pub = self.create_publisher(PointCloud2, '/lidar', 5)
        self.static = StaticTransformBroadcaster(self)
        self.create_subscription(String, '/lidar_perception/hub/status', self.on_status, 5)
        for n, z in ZED.items():
            self.create_subscription(CameraInfo, f'/zed_{z}/zed_node/rgb/color/rect/camera_info',
                                     lambda m, n=n: self.k.setdefault(n, np.array(m.k)),
                                     qos_profile_sensor_data)
            self.create_subscription(PointCloud2, f'/lidar_perception/hub/clouds/{z}',
                                     lambda m, n=n: self.on_cloud(n, m), qos_profile_sensor_data)
        self.voxels = VoxelClient(self, on_volume=self.on_volume)
        self.create_subscription(HeightGrid, '/perception/voxels/heights', self.on_heights, 5)
        self.create_subscription(DiagnosticStatus, '/system/heartbeat', self.on_beat, 5)

    def on_beat(self, m):
        if m.name == 'voxel_3d':
            self.work.append(float({v.key: v.value for v in m.values}['work_ms']))

    def on_status(self, m):
        if self.mount:
            return
        for n, z in ZED.items():
            pose = np.array(json.loads(m.data)['cameras'][z]['transform']['mount_to_base'])
            pose[:3, 3] += pose[:3, :3] @ LINK_FROM_CLOUD
            self.mount[n] = pose
        self.center = np.mean([p[:3, 3] for p in self.mount.values()], axis=0)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'base_link', 'os_lidar'
        t.transform.rotation.w = 1.0
        (t.transform.translation.x, t.transform.translation.y,
         t.transform.translation.z) = self.center.tolist()
        self.static.sendTransform(t)

    def on_cloud(self, n, m):
        self.last = time.time()
        if len(self.mount) < 4 or len(self.k) < 4:
            return
        raw = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, m.point_step)
        p = np.frombuffer(raw[:, :, :12].tobytes(), '<f4').reshape(-1, 3)
        ok = np.isfinite(p).all(1) & (p[:, 0] > 0.1)
        v, u = np.divmod(np.flatnonzero(ok), m.width)
        p = p[ok] @ self.mount[n][:3, :3].T + self.mount[n][:3, 3]
        x0, y0, x1, y1 = BODY
        keep = ~((p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1))
        tile = (v // 3 * 1000 + u // 3)[keep]
        self.cloud[n] = (convert.stamp_to_sec(m.header.stamp), p[keep].astype(np.float32), tile,
                         raw[:, :, 12:15].copy())
        if n != 'front' or len(self.cloud) < 4:
            return
        t = self.cloud['front'][0]
        if max(abs(c[0] - t) for c in self.cloud.values()) > MAX_AGE:
            self.skipped['old cloud'] += 1
            return
        m.header.frame_id = 'base_link'
        self.parts[t] = {'clouds': dict(self.cloud)}
        self.pub.publish(convert.xyz_to_cloud(
            np.concatenate([c[1] for c in self.cloud.values()]), m.header, intensity=True))
        self.sent += 1

    def on_heights(self, m):
        shape = (m.info.height, m.info.width)
        self.add(m.header, 'heights', {k: np.array(getattr(m, k)).reshape(shape) for k in (
            'occupancy', 'bottom', 'top', 'overhead', 'source')})

    def on_volume(self, client):
        v = client.volume
        self.add(client.header, 'volume', {
            'state': np.packbits(np.stack([v.state == s for s in (
                v.OCCUPIED, v.FREE, v.INFERRED)])),
            'boxes': v.boxes, 'ground': v.ground, 'ground_measured': v.ground_measured})

    def add(self, header, name, value):
        t = convert.stamp_to_sec(header.stamp)
        if t not in self.parts:
            return
        self.parts[t][name] = value
        if len(self.parts[t]) == 3:
            self.save(t, self.parts.pop(t))

    def save(self, t, p):
        data = {}
        for n, (stamp, points, tile, bgr) in p['clouds'].items():
            image = cv2.resize(bgr, (960, 600), interpolation=cv2.INTER_CUBIC)
            data.update({f'k_{n}': self.k[n], f'pose_{n}': self.mount[n] @ FROM_OPTICAL,
                         f'dt_{n}': stamp - t, f'lidar_{n}': points, f'tile_{n}': tile,
                         n: cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])[1]})
        np.savez(self.out / f'{self.saved:05d}.npz', t=t, pose=np.eye(4),
                 lidar_origin=self.center, **data, **p['volume'], **p['heights'])
        self.saved += 1


rclpy.init()
node = Trip(sys.argv[1])
end = time.time() + float(sys.argv[2])
while time.time() < end and time.time() - node.last < (6 if node.saved else 40):
    rclpy.spin_once(node, timeout_sec=0.2)
report = {'saved': node.saved, 'sent': node.sent, 'skipped': dict(node.skipped),
          'work_ms_median': float(np.median(node.work)), 'work_ms_max': max(node.work)}
(node.out / 'report.json').write_text(json.dumps(report))
print(report)
