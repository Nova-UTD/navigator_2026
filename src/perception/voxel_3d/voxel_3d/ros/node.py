# Package:   voxel_3d
# Filename:  node.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""ROS wrapper: LiDAR in, voxel volume, grids and projection services out."""
from dataclasses import fields

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import OccupancyGrid
from navigator_msgs.msg import HeightGrid, VoxelVolume
from navigator_msgs.srv import PixelsTo3D, ProjectPoints
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from voxel_3d.core import Config, Pipeline

from . import convert, viz
from .cameras import CameraBook


class Voxel3DNode(Node):
    """
    Turns each LiDAR scan into the voxel volume and publishes it.

    The callback only stores the newest scan and tick() processes it, so scans are skipped rather
    than queued if the computer is slow. The logic is in voxel_3d.core.
    """

    def __init__(self):
        super().__init__('voxel_3d')
        defaults = Config()
        self.cfg = Config(**{f.name: self.declare_parameter(
            f.name, getattr(defaults, f.name)).value for f in fields(Config)})

        def param(name, default):
            return self.declare_parameter(f'node.{name}', default).value
        self.base_frame = param('base_frame', 'base_link')
        self.world_frame = param('world_frame', 'map')
        self.lidar_frame = param('lidar_frame', 'hero/lidar')
        self.tf_wait_s = param('tf_wait_s', 0.3)
        names = param('camera_names', ['front'])
        topics = param('camera_info_topics', ['/carla/hero/rgb_front/camera_info'])
        if len(names) != len(topics):
            raise ValueError('camera_names and camera_info_topics must have the same length')

        self.pipeline = Pipeline(self.cfg)
        self.latest = None        # newest (nonground, ground, overhead)
        self.header = None        # of the frame in the volume
        self.arrived = None       # wall time the newest frame arrived
        self.frames = self.without_pose = 0
        self.work_ms = 0.0

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cameras = CameraBook(self, self.tf, self.base_frame, dict(zip(names, topics)))

        # The three parts of one scan, matched by stamp
        self.sync = TimeSynchronizer([
            Subscriber(self, PointCloud2, f'/perception/lidar/{part}')
            for part in ('nonground', 'ground', 'overhead')], 5)
        self.sync.registerCallback(self.store)

        self.voxels_pub = self.create_publisher(PointCloud2, '/perception/lidar/voxels', 1)
        self.volume_pub = self.create_publisher(VoxelVolume, '/perception/voxels/volume', 1)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/perception/voxels/grid', 1)
        self.heights_pub = self.create_publisher(HeightGrid, '/perception/voxels/heights', 1)
        self.viz_pub = self.create_publisher(MarkerArray, '/perception/voxels/viz', 1)
        self.heartbeat_pub = self.create_publisher(DiagnosticStatus, '/system/heartbeat', 1)
        self.create_service(PixelsTo3D, '/perception/voxels/pixels_to_3d', self.pixels_to_3d)
        self.create_service(ProjectPoints, '/perception/voxels/project_points',
                            self.project_points)

        self.viz_period = 1.0 / param('viz_hz', 5.0)
        self.last_viz = 0.0
        # Wall clock, so these keep running if the simulator's clock stops.
        self.wall = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(1.0 / param('tick_hz', 50.0), self.tick, clock=self.wall)
        self.create_timer(1.0, self.heartbeat, clock=self.wall)

    def now(self):
        """Wall time in seconds, which keeps running when the simulator is paused."""
        return self.wall.now().nanoseconds * 1e-9

    def store(self, *clouds):
        """Keep the newest scan: nonground, ground and overhead with the same stamp."""
        self.latest, self.arrived = clouds, self.now()

    def tick(self):
        """Process the newest scan, once the transforms it needs are there."""
        if self.latest is None:
            return
        header = self.latest[0].header
        if header.frame_id != self.base_frame:
            self.get_logger().error(
                f"LiDAR is in '{header.frame_id}', expected '{self.base_frame}'",
                throttle_duration_sec=5.0)
            self.latest = None
            return
        try:
            lidar = convert.transform_to_matrix(self.tf.lookup_transform(
                self.base_frame, self.lidar_frame, Time()).transform)[:3, 3]
        except TransformException as e:
            self.get_logger().warning(f'waiting for the LiDAR position: {e}',
                                      throttle_duration_sec=5.0)
            return
        pose = None
        if self.cfg.memory_enabled:
            try:
                pose = convert.transform_to_matrix(self.tf.lookup_transform(
                    self.world_frame, self.base_frame, Time.from_msg(header.stamp)).transform)
            except TransformException as e:
                if self.now() - self.arrived < self.tf_wait_s:
                    return  # try again at the next tick
                self.without_pose += 1
                self.get_logger().warning(f'no pose for this frame, so no memory: {e}',
                                          throttle_duration_sec=5.0)

        start = self.now()
        nonground, ground, overhead = (convert.cloud_to_xyz(c) for c in self.latest)
        self.latest = None
        frame = self.pipeline.step(ground, np.concatenate([nonground, overhead]), lidar, pose,
                                   convert.stamp_to_sec(header.stamp))
        self.header = header
        self.publish(frame, header)
        self.frames += 1
        self.work_ms = (self.now() - start) * 1e3

    def publish(self, frame, header):
        """Publish the results with the scan's stamp."""
        volume = self.pipeline.volume
        self.voxels_pub.publish(convert.xyz_to_cloud(volume.thinned_cloud(), header))
        self.grid_pub.publish(convert.flat_to_occupancy(frame.flat, self.cfg, header))
        # The big ones only cost time when somebody is listening
        if self.volume_pub.get_subscription_count():
            self.volume_pub.publish(convert.volume_to_msg(volume, header))
        if self.heights_pub.get_subscription_count():
            self.heights_pub.publish(convert.flat_to_heights(frame.flat, volume, header))
        if (self.viz_pub.get_subscription_count()
                and self.now() - self.last_viz >= self.viz_period):
            self.last_viz = self.now()
            self.viz_pub.publish(viz.markers(volume, frame.remembered, header))

    def _ready(self, response, name):
        """Camera for a service call, or None with the reason filled in."""
        camera, why = self.cameras.get(name)
        if self.header is None:
            camera, why = None, 'no LiDAR frame yet'
        response.success, response.message = camera is not None, why
        if camera is not None:
            response.header = self.header
        return camera

    def pixels_to_3d(self, request, response):
        """Service: camera pixels -> 3D points and grid cells."""
        camera = self._ready(response, request.camera)
        if camera is None:
            return response
        if len(request.u) != len(request.v):
            response.success, response.message = False, 'u and v must have the same length'
            return response
        hits = self.pipeline.volume.pixel_to_3d(np.array(request.u), np.array(request.v), camera)
        response.kind = hits.kind.astype(np.uint8).tolist()
        response.points = convert.array_to_points(hits.point)
        response.distance = hits.distance.tolist()
        response.column, response.row = hits.voxel[:, 0].tolist(), hits.voxel[:, 1].tolist()
        return response

    def project_points(self, request, response):
        """Service: 3D points -> camera pixels, and whether the camera can see them."""
        camera = self._ready(response, request.camera)
        if camera is None:
            return response
        points = convert.points_to_array(request.points)
        uv = camera.project(points)
        response.u, response.v = uv[:, 0].tolist(), uv[:, 1].tolist()
        response.visibility = self.pipeline.volume.visibility(
            points, camera, request.margin or None).astype(np.uint8).tolist()
        return response

    def heartbeat(self):
        """Once a second: STALE if no scan arrived in the last second."""
        age = None if self.arrived is None else self.now() - self.arrived
        ok = age is not None and age < 1.0
        self.heartbeat_pub.publish(DiagnosticStatus(
            level=DiagnosticStatus.OK if ok else DiagnosticStatus.STALE, name=self.get_name(),
            message='' if ok else 'no LiDAR frames',
            values=[KeyValue(key='frames', value=str(self.frames)),
                    KeyValue(key='frames_without_pose', value=str(self.without_pose)),
                    KeyValue(key='work_ms', value=f'{self.work_ms:.1f}')]))


def main():
    rclpy.init()
    node = Voxel3DNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
