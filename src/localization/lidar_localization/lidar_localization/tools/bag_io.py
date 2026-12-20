"""Read LiDAR scans, tf and poses from a ROS 2 bag with rosbags (no ROS needed)."""

from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, List, Optional, Tuple

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

from ..core.cloud import range_filter, xyz_from_buffer
from ..core.config import Config
from ..core.geometry import pose_from_xyz_quat, transform_points
from ..core.tf_buffer import TransformBuffer, TransformLookupError

TYPESTORE = get_typestore(Stores.ROS2_HUMBLE)
POSE_TYPES = ('geometry_msgs/msg/PoseWithCovarianceStamped', 'geometry_msgs/msg/PoseStamped', 'nav_msgs/msg/Odometry')


def _reader(bag: str) -> AnyReader:
    return AnyReader([Path(bag)], default_typestore=TYPESTORE)


def stamp_of(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _matrix(transform) -> np.ndarray:
    t, q = transform.translation, transform.rotation
    return pose_from_xyz_quat([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def topics(bag: str) -> dict:
    """topic -> (message type, message count)."""
    with _reader(bag) as reader:
        return {c.topic: (c.msgtype, c.msgcount) for c in reader.connections}


def read_tf(bag: str, tolerance_s: float = 0.1) -> TransformBuffer:
    tf = TransformBuffer(tolerance_s=tolerance_s)
    with _reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic in ('/tf', '/tf_static')]
        if not conns:
            # rosbags reads every topic when given no connections, so stop here.
            return tf
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            for t in msg.transforms:
                tf.add(t.header.frame_id, t.child_frame_id, stamp_of(t.header), _matrix(t.transform),
                       static=conn.topic == '/tf_static')
    return tf


@dataclass
class BagScan:
    stamp: float
    points: np.ndarray  # car frame, range filtered
    truth_pose: Optional[np.ndarray]  # true pose of the car in map_frame, if tf has it


def iter_scans(bag: str, lidar_topic: str, vehicle_frame: str, config: Config, tf: TransformBuffer,
               map_frame: str = 'map', truth_frame: str = '') -> Iterator[BagScan]:
    """Scans from lidar_topic, moved into vehicle_frame and range filtered, in bag order.

    truth_frame is the frame that holds the car's true pose (hero in CARLA). Leave it
    empty when the bag has no ground truth (the real car).
    """
    mount_cache = {}
    with _reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == lidar_topic]
        if not conns:
            raise ValueError(f'No topic {lidar_topic} in {bag}')
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            stamp = stamp_of(msg.header)
            fields = [(f.name, f.offset, f.datatype) for f in msg.fields]
            points = xyz_from_buffer(msg.data, msg.point_step, fields, msg.is_bigendian)
            lidar_frame = msg.header.frame_id.lstrip('/')
            if lidar_frame not in mount_cache:
                try:
                    # The mount never changes, so the closest recorded value is right even if this
                    # scan came before the first tf message (the bridge sends the mount on /tf).
                    mount_cache[lidar_frame] = tf.lookup(vehicle_frame, lidar_frame, stamp, nearest=True)
                except TransformLookupError as e:
                    raise TransformLookupError(
                        f'Cannot place the lidar ({lidar_frame}) on the car ({vehicle_frame}): {e}. '
                        'Record /tf and /tf_static, or pass the frame the points are already in '
                        'with --vehicle-frame.') from e
            points = range_filter(transform_points(points, mount_cache[lidar_frame]),
                                  config.min_range_m, config.max_range_m)
            truth = None
            if truth_frame:
                try:
                    truth = tf.lookup(map_frame, truth_frame, stamp)
                except TransformLookupError:
                    truth = None
            yield BagScan(stamp=stamp, points=points, truth_pose=truth)


def read_poses(bag: str, topic: str) -> List[Tuple[float, np.ndarray]]:
    """(stamp, 4x4 pose) from a PoseWithCovarianceStamped, PoseStamped or Odometry topic."""
    out = []
    with _reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            raise ValueError(f'No topic {topic} in {bag}')
        if conns[0].msgtype not in POSE_TYPES:
            raise ValueError(f'{topic} is a {conns[0].msgtype}; expected one of {POSE_TYPES}')
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            pose = msg.pose if conn.msgtype.endswith('PoseStamped') else msg.pose.pose
            p, q = pose.position, pose.orientation
            out.append((stamp_of(msg.header), pose_from_xyz_quat([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])))
    return out


def message_count(bag: str, topic: str) -> int:
    return topics(bag).get(topic, (None, 0))[1]
