"""RViz markers: where the localizer thinks the car is, and the trail of where it has been."""

from typing import Sequence

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .convert import matrix_to_pose

ESTIMATE_COLOUR = ColorRGBA(r=1.0, g=0.3, b=0.1, a=1.0)
ODOMETRY_COLOUR = ColorRGBA(r=0.75, g=0.3, b=1.0, a=1.0)


def trail(poses: Sequence[np.ndarray], frame_id: str, stamp: Time, ns: str, colour: ColorRGBA) -> MarkerArray:
    """A line through a list of poses."""
    line = Marker()
    line.header.frame_id = frame_id
    line.header.stamp = stamp
    line.ns = ns
    line.id = 0
    line.type = Marker.LINE_STRIP
    line.action = Marker.ADD
    line.pose.orientation.w = 1.0
    line.scale.x = 0.3
    line.color = colour
    line.points = [Point(x=float(T[0, 3]), y=float(T[1, 3]), z=float(T[2, 3])) for T in poses]
    return MarkerArray(markers=[line] if len(line.points) >= 2 else [])


def markers(pose: np.ndarray, trail: Sequence[np.ndarray], frame_id: str, stamp: Time) -> MarkerArray:
    arrow = Marker()
    arrow.header.frame_id = frame_id
    arrow.header.stamp = stamp
    arrow.ns = 'lidar_localization/pose'
    arrow.id = 0
    arrow.type = Marker.ARROW
    arrow.action = Marker.ADD
    arrow.pose = matrix_to_pose(pose)
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 3.0, 0.6, 0.6
    arrow.color = ESTIMATE_COLOUR

    line = Marker()
    line.header.frame_id = frame_id
    line.header.stamp = stamp
    line.ns = 'lidar_localization/trail'
    line.id = 1
    line.type = Marker.LINE_STRIP
    line.action = Marker.ADD
    line.pose.orientation.w = 1.0
    line.scale.x = 0.3
    line.color = ESTIMATE_COLOUR
    line.points = [Point(x=float(T[0, 3]), y=float(T[1, 3]), z=float(T[2, 3])) for T in trail]
    return MarkerArray(markers=[arrow, line] if len(line.points) >= 2 else [arrow])
