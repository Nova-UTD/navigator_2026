"""Experiment-only visuals that need CARLA's truth (runs inside the navigator container).

The localizer never sees the truth; this draws it next to the localizer's output:
  /loc_test/true_trail      where the car really went (blue)
  /loc_test/status          a label above the car: distance, live error, map matches
  /loc_test/reference_map   the correct (ground_truth) map, to compare with a SLAM map
  tf map -> slam_map        places a SLAM map in CARLA's frame (from its metadata), so it
                            can be drawn on top of the truth
It also prints a "LIVE ..." line every few seconds, which the experiment command shows.

    live_viz.py --mode build
    live_viz.py --mode localize --map-dir <map> [--reference-dir <ground_truth map>]
"""
import argparse
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from lidar_localization.core.geometry import wrap_angle, xyz_quat_from_pose, yaw_of
from lidar_localization.core.map_db import global_map, load_map
from lidar_localization.ros import convert

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
BLUE = ColorRGBA(r=0.2, g=0.55, b=1.0, a=1.0)


class LiveViz(Node):
    def __init__(self, a):
        super().__init__('localization_experiment_viz',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.a = a
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.trail, self.distance = [], 0.0
        self.estimate = None  # (stamp, 4x4 in the estimate's frame, frame id)
        self.matches = 0
        self.alignment = np.eye(4)  # T_map_<estimate frame>
        self.errors = []  # recent (error, cross)
        self.trail_pub = self.create_publisher(MarkerArray, '/loc_test/true_trail', 1)
        self.status_pub = self.create_publisher(MarkerArray, '/loc_test/status', 1)

        if a.mode == 'localize':
            meta = load_map(a.map_dir).metadata
            if meta.get('mode') == 'slam':
                if not meta.get('truth_alignment'):
                    self.get_logger().warn('This SLAM map has no truth_alignment: it can\'t be drawn in '
                                           'CARLA\'s frame, and live errors are not shown')
                else:
                    self.alignment = np.array(meta['truth_alignment'], dtype=float).reshape(4, 4)
                self.static = StaticTransformBroadcaster(self)
                t = TransformStamped()
                t.header.frame_id, t.child_frame_id = 'map', 'slam_map'
                xyz, q = xyz_quat_from_pose(self.alignment)
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, xyz)
                (t.transform.rotation.x, t.transform.rotation.y,
                 t.transform.rotation.z, t.transform.rotation.w) = map(float, q)
                self.static.sendTransform(t)
            if a.reference_dir:
                ref = global_map(load_map(a.reference_dir), 0.5)
                self.ref_pub = self.create_publisher(PointCloud2, '/loc_test/reference_map', LATCHED)
                self.ref_pub.publish(convert.xyz_to_cloud(ref, 'map', self.get_clock().now().to_msg()))
            self.create_subscription(PoseWithCovarianceStamped, '/localization/lidar_pose', self.on_estimate, 10)
            self.create_subscription(String, '/localization/debug/match', self.on_match, 10)
        self.create_timer(0.5, self.tick)
        self.create_timer(a.log_every, self.log)

    def on_estimate(self, msg):
        self.estimate = (msg.header.stamp, convert.pose_to_matrix(msg.pose.pose), msg.header.frame_id)

    def on_match(self, msg):
        self.matches += 1

    def truth(self, stamp=None):
        try:
            t = self.tf.lookup_transform('map', 'hero', stamp or Time())
            return convert.transform_to_matrix(t.transform)
        except TransformException:
            return None

    def tick(self):
        now = self.truth()
        if now is None:
            return
        if not self.trail or np.linalg.norm(now[:2, 3] - self.trail[-1][:2, 3]) > 0.5:
            if self.trail:
                self.distance += float(np.linalg.norm(now[:2, 3] - self.trail[-1][:2, 3]))
            self.trail.append(now)
        line = Marker(ns='true_trail', id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
        line.header.frame_id = 'map'
        line.pose.orientation.w = 1.0
        line.scale.x = 0.35
        line.color = BLUE
        line.points = [Point(x=float(T[0, 3]), y=float(T[1, 3]), z=float(T[2, 3]) + 0.2) for T in self.trail[-3000:]]
        if len(line.points) >= 2:
            self.trail_pub.publish(MarkerArray(markers=[line]))
        self.status_pub.publish(MarkerArray(markers=[self.label()]))

    def live_error(self):
        if self.estimate is None:
            return None
        stamp, pose, _ = self.estimate
        truth = self.truth(Time.from_msg(stamp)) if stamp else None
        if truth is None:
            return None
        est = self.alignment @ pose
        d = est[:2, 3] - truth[:2, 3]
        yaw = yaw_of(truth)
        cross = -d[0] * math.sin(yaw) + d[1] * math.cos(yaw)
        heading = math.degrees(float(wrap_angle(yaw_of(est) - yaw)))
        return float(np.hypot(*d)), float(cross), heading

    def label(self):
        m = Marker(ns='status', id=0, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        m.header.frame_id = 'hero'
        m.pose.position.z = 7.0
        m.pose.orientation.w = 1.0
        m.scale.z = 1.6
        if self.a.mode == 'build':
            m.text = f'MAPPING DRIVE  {self.distance:.0f} m'
            m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            return m
        err = self.live_error()
        if err is None:
            m.text = f'{self.distance:.0f} m  |  waiting for the first map match (~60 m)'
            m.color = ColorRGBA(r=1.0, g=1.0, b=0.4, a=1.0)
            return m
        e, cross, heading = err
        self.errors.append((e, cross))
        m.text = (f'error {e:.2f} m  (sideways {abs(cross):.2f} m, heading {abs(heading):.1f}°)  |  '
                  f'{self.matches} map matches  |  {self.distance:.0f} m')
        good, bad = 0.3, 1.0
        m.color = (ColorRGBA(r=0.3, g=1.0, b=0.3, a=1.0) if e < good else
                   ColorRGBA(r=1.0, g=0.8, b=0.2, a=1.0) if e < bad else ColorRGBA(r=1.0, g=0.3, b=0.3, a=1.0))
        return m

    def log(self):
        if self.a.mode == 'build':
            print(f'LIVE {json.dumps({"distance_m": round(self.distance)})}', flush=True)
            return
        recent = self.errors[-20:]
        self.errors = self.errors[-200:]
        info = {'distance_m': round(self.distance), 'matches': self.matches,
                'localized': self.estimate is not None}
        if recent:
            info['error_m'] = round(float(np.mean([e for e, _ in recent])), 2)
            info['sideways_m'] = round(float(np.mean([abs(c) for _, c in recent])), 2)
        print(f'LIVE {json.dumps(info)}', flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--mode', choices=('build', 'localize'), required=True)
    p.add_argument('--map-dir', default='')
    p.add_argument('--reference-dir', default='')
    p.add_argument('--log-every', type=float, default=5.0)
    a = p.parse_args()
    rclpy.init()
    node = LiveViz(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
