"""lidar_localization node: the ROS plumbing around core.localizer.Localizer.

Listens:   input_topic (sensor_msgs/PointCloud2), raw LiDAR
           tf: vehicle_frame <- the cloud's frame (where the LiDAR is mounted on the car)
           world_info_topic (carla_msgs/CarlaWorldInfo), CARLA only: which town is loaded
Publishes: /localization/lidar_pose (geometry_msgs/PoseWithCovarianceStamped), one per scan once localized
           /localization/lidar_pose/viz (visualization_msgs/MarkerArray), the pose and its trail
           /localization/global_map (sensor_msgs/PointCloud2, latched), the loaded map for RViz
           /system/heartbeat (diagnostic_msgs/DiagnosticStatus), 1 Hz
  With publish_debug (for experiments; see experiments/README.md), also what's going on inside:
           /localization/debug/scan             the current scan, placed by the ESTIMATE (map frame)
           /localization/debug/kiss_local_map   KISS-ICP's rolling local map (map frame)
           /localization/debug/live_chunk       the chunk being built (map frame)
           /localization/debug/matched_chunk    the stored chunk the last match used (map frame)
           /localization/debug/odometry_trail   KISS-ICP alone, from the first match on (drifts)
           /localization/debug/step             JSON per scan: stamp, where the time went, how far behind
           /localization/debug/match            JSON per map match: stamp, chunk, inliers, correction

Every scan must reach KISS-ICP, in order. Two threads:
- the ROS thread (rclpy.spin) only takes scans in and queues them, so ROS's own
  queue never overflows while a slow scan (a map match takes ~1 s) is processed;
- the worker thread localizes the queued scans, oldest first.
If the worker falls behind by more than scan_queue_size scans, the oldest are
dropped, counted (scans_dropped) and warned about.
"""

import collections
import json
import os
import threading
import time

import numpy as np
import rclpy
import rclpy.time
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from kiss_icp.voxelization import voxel_down_sample
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from ..core.cloud import range_filter
from ..core.config import Config
from ..core.geometry import transform_points
from ..core.localizer import Localizer, Status
from ..core.map_db import MapMismatchError, check_compatible, global_map, load_map
from . import convert, viz

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class LidarLocalizationNode(Node):
    def __init__(self):
        # Every setting comes from the params file; nothing has a default in code.
        super().__init__('lidar_localization', automatically_declare_parameters_from_overrides=True)
        p = {name: param.value for name, param in self.get_parameters_by_prefix('').items()}
        self.cfg = Config.from_mapping(p)
        self.input_topic = p['input_topic']
        self.vehicle_frame = p['vehicle_frame']
        self.map_frame = p['map_frame']
        self.map_dir = p['map_dir']
        self.trail_length = int(p['trail_length'])
        self.tf_timeout_s = float(p['tf_timeout_s'])
        world_info_topic = p['world_info_topic']
        self.publish_debug = bool(p['publish_debug'])
        self.debug_every = max(1, int(p['debug_every_n_scans']))

        self.max_threads = int(p['max_threads'])
        # (scan, wall time it arrived, how late it arrived in sim seconds)
        self.queue = collections.deque(maxlen=int(p['scan_queue_size']))
        self.wake = threading.Event()
        self.lock = threading.Lock()
        self.uncounted_drops = 0  # dropped by us since the last processed scan (not "never arrived")
        self.running = True
        self.mounts = {}  # lidar frame -> T_vehicle_lidar, looked up once (the mount doesn't move)
        self.trail = collections.deque(maxlen=self.trail_length)
        self.localizer = None
        self.status = 'starting'
        self.level = DiagnosticStatus.WARN
        self.town = None  # set from world_info in CARLA
        self.town_checked = False
        self.stats = {'scans': 0, 'matches': 0, 'dropped': 0, 'missed': 0, 'step_ms': collections.deque(maxlen=100),
                      'total_ms': collections.deque(maxlen=100), 'wait_ms': collections.deque(maxlen=100)}
        self.last_scan_stamp = None
        self.scan_intervals = collections.deque(maxlen=50)  # recent normal time between scans (s)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/localization/lidar_pose', 10)
        self.viz_pub = self.create_publisher(MarkerArray, '/localization/lidar_pose/viz', 1)
        self.map_pub = self.create_publisher(PointCloud2, '/localization/global_map', LATCHED)
        self.heartbeat_pub = self.create_publisher(DiagnosticStatus, '/system/heartbeat', 10)
        if self.publish_debug:
            names = ('scan', 'kiss_local_map', 'live_chunk')
            self.debug_clouds = {n: self.create_publisher(PointCloud2, f'/localization/debug/{n}', 2) for n in names}
            self.matched_pub = self.create_publisher(PointCloud2, '/localization/debug/matched_chunk', LATCHED)
            self.odom_trail_pub = self.create_publisher(MarkerArray, '/localization/debug/odometry_trail', 1)
            self.step_pub = self.create_publisher(String, '/localization/debug/step', 50)
            self.match_pub = self.create_publisher(String, '/localization/debug/match', 10)
            self.map_from_first_fix = None  # KISS-ICP frame -> map, frozen at the first match
            self.odom_trail = collections.deque(maxlen=self.trail_length)

        self.db = self._load_map()
        if self.db is not None and p['publish_map']:
            points = global_map(self.db, float(p['global_map_voxel_m']))
            self.map_pub.publish(convert.xyz_to_cloud(points, self.map_frame, self.get_clock().now().to_msg()))

        # Reliable by default: a CARLA scan is ~1 MB, split into many packets, and best-effort
        # drops the whole scan if one packet is lost (13-29% of scans in a CARLA test).
        reliability = {'reliable': ReliabilityPolicy.RELIABLE, 'best_effort': ReliabilityPolicy.BEST_EFFORT}
        if p['input_reliability'] not in reliability:
            raise ValueError(f'input_reliability must be reliable or best_effort, not {p["input_reliability"]}')
        lidar_qos = QoSProfile(depth=int(p['scan_queue_size']), reliability=reliability[p['input_reliability']])
        self.create_subscription(PointCloud2, self.input_topic, self._on_scan, lidar_qos)
        if world_info_topic:
            try:
                from carla_msgs.msg import CarlaWorldInfo  # only needed in CARLA
            except ImportError:
                self._fail(f'carla_msgs is not built, so the town on {world_info_topic} can\'t be checked. '
                           'Build it (src/msg/ros-carla-msgs) or set world_info_topic to "".')
            else:
                # Like lane_map: one latched and one volatile subscription, so the town arrives
                # whichever QoS the bridge publishes it with. Localizing doesn't wait for it.
                self.create_subscription(CarlaWorldInfo, world_info_topic, self._on_world_info, LATCHED)
                self.create_subscription(CarlaWorldInfo, world_info_topic, self._on_world_info, 1)
        self.create_timer(1.0, self.heartbeat)
        self.get_logger().info(f'{os.cpu_count()} CPUs; KISS-ICP threads: {self.max_threads or "all"}; '
                               f'OMP_NUM_THREADS={os.environ.get("OMP_NUM_THREADS", "unset")}')
        self.worker = threading.Thread(target=self._work, name='localizer', daemon=True)
        self.worker.start()

    # Callbacks only store what arrived.
    def _on_scan(self, msg: PointCloud2):
        if self.localizer is None:
            return  # still adding the map to MapClosures; KISS-ICP simply starts at the first scan after
        arrived = time.monotonic()
        late_s = (self.get_clock().now().nanoseconds * 1e-9) - convert.stamp_to_seconds(msg.header.stamp)
        if len(self.queue) == self.queue.maxlen:
            with self.lock:
                self.stats['dropped'] += 1
                self.uncounted_drops += 1
            self.get_logger().warn(
                f'The localizer is {self.queue.maxlen} scans behind: dropped the oldest '
                f'({self.stats["dropped"]} so far). KISS-ICP needs every scan.', throttle_duration_sec=5.0)
        self.queue.append((msg, arrived, late_s))
        self.wake.set()

    def _on_world_info(self, msg):
        self.town = msg.map_name

    def _load_map(self):
        try:
            db = load_map(self.map_dir)
            for warning in check_compatible(db.metadata, self.cfg):
                self.get_logger().warn(warning)
            self.get_logger().info(f'Loaded {len(db)} local maps from {self.map_dir}')
            return db
        except (FileNotFoundError, MapMismatchError) as e:
            self._fail(str(e))
            return None

    def _fail(self, message: str):
        self.status = message
        self.level = DiagnosticStatus.ERROR
        self.get_logger().error(message)

    def _check_town(self):
        """Once the loaded CARLA town is known, refuse a map built for another town."""
        self.town_checked = True
        try:
            check_compatible(self.db.metadata, self.cfg, town=self.town)
            self.get_logger().info(f'Town {self.town} matches the map')
        except MapMismatchError as e:
            self._fail(str(e))

    def _work(self):
        """The worker thread: localize queued scans, oldest first."""
        while self.running and rclpy.ok():
            self.wake.wait(0.1)
            self.wake.clear()
            if self.level == DiagnosticStatus.ERROR:
                continue
            if self.town is not None and not self.town_checked:
                self._check_town()
                if self.level == DiagnosticStatus.ERROR:
                    continue
            if self.localizer is None:
                self.get_logger().info('Adding the map to MapClosures ...')
                self.localizer = Localizer(self.cfg, self.db, max_threads=self.max_threads)
                self.get_logger().info('Map added, localizing')
                self.status = Status.WAITING.value
            while self.queue and self.running:
                try:
                    self._process(*self.queue.popleft())
                except Exception as e:  # keep the thread alive, but loudly
                    self._fail(f'Localizing a scan failed: {e!r}')
                    raise

    def _mount(self, lidar_frame: str):
        if lidar_frame == self.vehicle_frame:
            return np.eye(4)
        if lidar_frame not in self.mounts:
            t = self.tf_buffer.lookup_transform(self.vehicle_frame, lidar_frame, rclpy.time.Time(),
                                                timeout=Duration(seconds=self.tf_timeout_s))
            self.mounts[lidar_frame] = convert.transform_to_matrix(t.transform)
        return self.mounts[lidar_frame]

    def _process(self, msg: PointCloud2, arrived: float, late_s: float):
        start_wall, start_cpu = time.monotonic(), time.process_time()
        waiting = len(self.queue)
        try:
            mount = self._mount(msg.header.frame_id.lstrip('/'))
        except TransformException as e:
            self.status = f'no tf {self.vehicle_frame} <- {msg.header.frame_id}: {e}'
            self.get_logger().warn(self.status, throttle_duration_sec=5.0)
            return
        self._count_missed(convert.stamp_to_seconds(msg.header.stamp))
        points = range_filter(transform_points(convert.cloud_to_xyz(msg), mount),
                              self.cfg.min_range_m, self.cfg.max_range_m)
        start, step_cpu = time.monotonic(), time.process_time()
        result = self.localizer.step(points)
        step_ms = (time.monotonic() - start) * 1000.0
        # CPU time of the whole process during the step, over its wall time: how many cores
        # KISS-ICP / MapClosures / Open3D kept busy. Far more than the useful number = threads fighting.
        step_cores = (time.process_time() - step_cpu) * 1000.0 / max(step_ms, 1e-3)
        self.stats['step_ms'].append(step_ms)
        self.stats['scans'] += 1
        self.status = result.status.value
        if result.matched:
            self.stats['matches'] += 1
            self.get_logger().info(f'Matched map chunk {result.match_chunk} ({result.match_inliers} inliers, '
                                   f'correction {result.match_jump_m:.2f} m)')
        if result.pose is not None:
            self.pose_pub.publish(convert.pose_with_covariance(
                result.pose, self.map_frame, msg.header.stamp, self.cfg.position_stddev_m,
                self.cfg.heading_stddev_rad))
            self.trail.append(result.pose)
            self.viz_pub.publish(viz.markers(result.pose, list(self.trail), self.map_frame, msg.header.stamp))
        if self.publish_debug:
            self._publish_debug(msg.header.stamp, points, result)
        done = time.monotonic()
        total_ms = (done - start_wall) * 1000.0
        wait_ms = (start_wall - arrived) * 1000.0
        self.stats['total_ms'].append(total_ms)
        self.stats['wait_ms'].append(wait_ms)
        if self.publish_debug:
            # Where this scan's time went (wall ms unless noted):
            #   late_ms: sim time when it reached the node minus its stamp (sim ms; transport + ROS queue)
            #   wait_ms: arrived -> the worker started on it (our queue)
            #   prep_ms: reading the cloud, mount, range filter; step_ms: the localizer;
            #   publish_ms: the pose, markers and debug views; total_ms: all of _process
            #   behind_ms: arrived -> done; waiting: scans still queued when it started
            self.step_pub.publish(String(data=json.dumps({
                'stamp': convert.stamp_to_seconds(msg.header.stamp), 'step_ms': round(step_ms, 2),
                'localized': result.pose is not None, 'late_ms': round(late_s * 1000.0, 1),
                'wait_ms': round(wait_ms, 1), 'prep_ms': round((start - start_wall) * 1000.0, 1),
                'publish_ms': round((done - start) * 1000.0 - step_ms, 1), 'total_ms': round(total_ms, 1),
                'behind_ms': round((done - arrived) * 1000.0, 1), 'waiting': waiting,
                'cpu_ms': round((time.process_time() - start_cpu) * 1000.0, 1),
                'step_cores': round(step_cores, 1)})))

    def _count_missed(self, stamp):
        """Count scans that never arrived (gaps in the scan times). KISS-ICP needs every scan:
        a few missing in a row can make it diverge, so make losses visible."""
        if self.last_scan_stamp is not None and stamp > self.last_scan_stamp:
            dt = stamp - self.last_scan_stamp
            normal = float(np.median(self.scan_intervals)) if self.scan_intervals else None
            with self.lock:
                dropped, self.uncounted_drops = self.uncounted_drops, 0
            if normal and dt > 1.5 * normal:
                missed = int(round(dt / normal)) - 1 - dropped  # scans we dropped ourselves are counted already
                if missed <= 0:
                    self.last_scan_stamp = stamp
                    return
                self.stats['missed'] += missed
                self.get_logger().warn(
                    f'{missed} lidar scan(s) never arrived ({self.stats["missed"]} so far). KISS-ICP needs every '
                    f'scan: check input_reliability matches the lidar publisher.', throttle_duration_sec=10.0)
            else:
                self.scan_intervals.append(dt)
        self.last_scan_stamp = stamp

    def _publish_debug(self, stamp, points, result):
        """Show what the localizer is doing: only presentation, nothing here changes the estimate."""
        t = convert.stamp_to_seconds(stamp)
        if result.matched:
            self.match_pub.publish(String(data=json.dumps({
                'stamp': t, 'chunk': result.match_chunk, 'inliers': result.match_inliers,
                'correction_m': round(result.match_jump_m, 3)})))
            chunk = self.db.points[result.match_chunk]
            self.matched_pub.publish(convert.xyz_to_cloud(
                transform_points(chunk, self.db.poses[result.match_chunk]), self.map_frame, stamp))
        T = self.localizer.map_from_odometry()
        if T is None:
            return
        cloud = lambda pts: convert.xyz_to_cloud(pts, self.map_frame, stamp)
        self.debug_clouds['scan'].publish(cloud(transform_points(voxel_down_sample(points, 0.2), result.pose)))
        if self.map_from_first_fix is None:
            self.map_from_first_fix = T
        self.odom_trail.append(self.map_from_first_fix @ self.localizer.odometry_pose)
        if self.stats['scans'] % self.debug_every == 0:
            self.debug_clouds['kiss_local_map'].publish(cloud(transform_points(self.localizer.kiss_local_map(), T)))
            self.debug_clouds['live_chunk'].publish(cloud(transform_points(self.localizer.live_chunk(), T)))
            self.odom_trail_pub.publish(viz.trail(list(self.odom_trail), self.map_frame, stamp,
                                                  'lidar_localization/odometry_trail', viz.ODOMETRY_COLOUR))

    def heartbeat(self):
        msg = DiagnosticStatus()
        msg.name = self.get_name()
        msg.hardware_id = 'lidar_localization'
        if self.level != DiagnosticStatus.ERROR:
            localized = self.localizer is not None and self.localizer.status == Status.LOCALIZED
            msg.level = DiagnosticStatus.OK if localized else DiagnosticStatus.WARN
        else:
            msg.level = self.level
        msg.message = self.status
        step, total, wait = self.stats['step_ms'], self.stats['total_ms'], self.stats['wait_ms']
        msg.values = [
            KeyValue(key='scans', value=str(self.stats['scans'])),
            KeyValue(key='map_matches', value=str(self.stats['matches'])),
            KeyValue(key='scans_dropped', value=str(self.stats['dropped'])),
            KeyValue(key='scans_missed', value=str(self.stats['missed'])),
            KeyValue(key='step_ms_mean', value=f'{np.mean(step):.1f}' if step else '-'),
            KeyValue(key='step_ms_max', value=f'{np.max(step):.1f}' if step else '-'),
            KeyValue(key='scan_ms_mean', value=f'{np.mean(total):.1f}' if total else '-'),
            KeyValue(key='wait_ms_max', value=f'{np.max(wait):.1f}' if wait else '-'),
            KeyValue(key='scans_queued', value=str(len(self.queue))),
        ]
        self.heartbeat_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.wake.set()
        node.worker.join(timeout=5.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
