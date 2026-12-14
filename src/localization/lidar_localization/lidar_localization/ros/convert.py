"""ROS messages <-> numpy. The only place that knows message layouts."""

import array

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Transform
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

from ..core.cloud import xyz_from_buffer, xyz_to_buffer
from ..core.geometry import pose_from_xyz_quat, xyz_quat_from_pose


def stamp_to_seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    """Finite x, y, z of a PointCloud2 as (N, 3), in the message's frame."""
    fields = [(f.name, f.offset, f.datatype) for f in msg.fields]
    return xyz_from_buffer(msg.data, msg.point_step, fields, msg.is_bigendian)


def xyz_to_cloud(points: np.ndarray, frame_id: str, stamp: Time) -> PointCloud2:
    data, point_step, fields = xyz_to_buffer(points)
    msg = PointCloud2()
    msg.header = Header(frame_id=frame_id, stamp=stamp)
    msg.height = 1
    msg.width = len(points)
    msg.fields = [PointField(name=name, offset=offset, datatype=datatype, count=1)
                  for name, offset, datatype in fields]
    msg.is_bigendian = False
    msg.point_step = point_step
    msg.row_step = point_step * len(points)
    # rclpy checks every byte when data is set from bytes (~220 ms for a 250k-point cloud, enough to
    # make the node fall behind and drop scans); an array.array('B') takes its fast path (~0.1 ms).
    buffer = array.array('B')
    buffer.frombytes(data)
    msg.data = buffer
    msg.is_dense = True
    return msg


def transform_to_matrix(t: Transform) -> np.ndarray:
    return pose_from_xyz_quat([t.translation.x, t.translation.y, t.translation.z],
                              [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])


def matrix_to_pose(T: np.ndarray) -> Pose:
    xyz, q = xyz_quat_from_pose(T)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in q)
    return pose


def pose_to_matrix(pose: Pose) -> np.ndarray:
    p, q = pose.position, pose.orientation
    return pose_from_xyz_quat([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def pose_with_covariance(T: np.ndarray, frame_id: str, stamp: Time,
                         position_stddev_m: float, heading_stddev_rad: float) -> PoseWithCovarianceStamped:
    """The car's pose with a diagonal covariance: position_stddev on x, y, z; heading_stddev on the rotations."""
    msg = PoseWithCovarianceStamped()
    msg.header = Header(frame_id=frame_id, stamp=stamp)
    msg.pose.pose = matrix_to_pose(T)
    cov = np.zeros((6, 6))
    cov[0, 0] = cov[1, 1] = cov[2, 2] = position_stddev_m ** 2
    cov[3, 3] = cov[4, 4] = cov[5, 5] = heading_stddev_rad ** 2
    msg.pose.covariance = [float(v) for v in cov.reshape(36)]
    return msg
