# Package:   voxel_3d
# Filename:  test_ros.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Message conversions and the running node. Skipped where ROS isn't installed."""
import time

import numpy as np
import pytest
from scene import camera_pose, cameras, LIDAR, scan

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from navigator_msgs.msg import HeightGrid  # noqa: E402
from navigator_msgs.srv import PixelsTo3D, ProjectPoints  # noqa: E402
from sensor_msgs.msg import CameraInfo, PointCloud2  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

from voxel_3d.core import Config, flatten, VoxelVolume  # noqa: E402
from voxel_3d.ros import convert, viz  # noqa: E402
from voxel_3d.ros.client import VoxelClient  # noqa: E402
from voxel_3d.ros.node import Voxel3DNode  # noqa: E402

POST = (10.0, -0.5, 0.0, 10.4, 0.5, 1.6)


def quaternion(r):
    """Rotation matrix -> (x, y, z, w), by its eigenvector of eigenvalue 1."""
    k = np.array([[r[0, 0] - r[1, 1] - r[2, 2], r[1, 0] + r[0, 1], r[2, 0] + r[0, 2],
                   r[2, 1] - r[1, 2]],
                  [r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], r[2, 1] + r[1, 2],
                   r[0, 2] - r[2, 0]],
                  [r[2, 0] + r[0, 2], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1],
                   r[1, 0] - r[0, 1]],
                  [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)]]) / 3
    return np.linalg.eigh(k)[1][:, -1]


def make_tf(parent, child, pose):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(
        float, pose[:3, 3])
    q = t.transform.rotation
    q.x, q.y, q.z, q.w = map(float, quaternion(pose[:3, :3]))
    return t


def test_cloud_round_trip_drops_bad_points():
    xyz = np.array([[1, 2, 3], [np.nan, 0, 0], [4, 5, 6]], np.float32)
    msg = convert.xyz_to_cloud(xyz, Header(frame_id='base_link'))
    np.testing.assert_array_equal(convert.cloud_to_xyz(msg), xyz[[0, 2]])
    assert len(convert.cloud_to_xyz(PointCloud2())) == 0


def test_transform_to_matrix():
    pose = camera_pose((0.7, 0.15, 1.88), 70)
    np.testing.assert_allclose(
        convert.transform_to_matrix(make_tf('a', 'b', pose).transform), pose, atol=1e-6)


def test_volume_round_trip_and_grid_layout():
    v = VoxelVolume(Config())
    v.build(*scan([POST]), LIDAR)
    header = Header(frame_id='base_link')
    back = convert.msg_to_volume(convert.volume_to_msg(v, header))
    np.testing.assert_array_equal(back.state, v.state)
    np.testing.assert_array_equal(back.boxes, v.boxes)
    np.testing.assert_array_equal(back.ground, v.ground)
    np.testing.assert_array_equal(back.ground_measured, v.ground_measured)
    flat = flatten(v)
    grid = convert.flat_to_heights(flat, v, header)
    cell = np.argwhere(flat.grid == 100)[0]
    i = cell[1] * grid.info.width + cell[0]
    assert grid.occupancy[i] == 100
    assert grid.top[i] == pytest.approx(flat.top[tuple(cell)])
    assert len(viz.markers(v, np.zeros((2, 3)), header).markers[1].points) == 2


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_node_end_to_end(ros):
    """Publish a scan, then check the topics, both services and the client library."""
    node, other = Voxel3DNode(), rclpy.create_node('other_node')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(other)
    camera = cameras()['front']
    tf = StaticTransformBroadcaster(other)
    lidar = np.eye(4)
    lidar[:3, 3] = LIDAR
    tf.sendTransform([
        make_tf('map', 'base_link', np.eye(4)), make_tf('base_link', 'hero/lidar', lidar),
        make_tf('base_link', 'cam', camera_pose((0.7, -0.15, 1.88), 0))])
    info = CameraInfo(header=Header(frame_id='cam'), width=800, height=600)
    info.k = camera.k.ravel().tolist()
    info_pub = other.create_publisher(CameraInfo, '/carla/hero/rgb_front/camera_info', 1)
    pubs = [other.create_publisher(PointCloud2, f'/perception/lidar/{p}', 5)
            for p in ('nonground', 'ground', 'overhead')]
    got = {}
    for kind, topic in ((OccupancyGrid, 'grid'), (HeightGrid, 'heights')):
        other.create_subscription(kind, f'/perception/voxels/{topic}',
                                  lambda m, t=topic: got.__setitem__(t, m), 1)
    client = VoxelClient(other)
    ground, obstacles = scan([POST])

    deadline = time.time() + 20
    while time.time() < deadline and not (
            len(got) == 2 and client.volume and client.camera('front')[0]
            and node.cameras.get('front')[0]):
        header = Header(frame_id='base_link', stamp=other.get_clock().now().to_msg())
        for pub, xyz in zip(pubs, (obstacles, ground, np.empty((0, 3)))):
            pub.publish(convert.xyz_to_cloud(xyz, header))
        info_pub.publish(info)
        for _ in range(20):
            executor.spin_once(timeout_sec=0.01)
    assert len(got) == 2 and client.volume is not None

    def call(kind, name, request):
        c = other.create_client(kind, f'/perception/voxels/{name}')
        assert c.wait_for_service(5)
        future = c.call_async(request)
        executor.spin_until_future_complete(future, 5)
        return future.result()

    behind, side = np.array([[16.0, -0.15, 0.3]]), np.array([[10.0, 3.0, 0.0]])
    uv = np.vstack([camera.project(behind), camera.project(side)])
    r = call(PixelsTo3D, 'pixels_to_3d', PixelsTo3D.Request(
        camera='front', u=uv[:, 0].tolist(), v=uv[:, 1].tolist()))
    assert r.success, r.message
    assert list(r.kind) == [r.OBSTACLE, r.GROUND]
    assert r.points[0].x == pytest.approx(10.0, abs=0.21)
    assert (r.points[1].x, r.points[1].y) == pytest.approx((10.0, 3.0), abs=0.05)
    assert got['grid'].data[r.row[0] * got['grid'].info.width + r.column[0]] == 100

    r = call(ProjectPoints, 'project_points', ProjectPoints.Request(
        camera='front', points=convert.array_to_points(np.vstack([behind, side]))))
    assert list(r.visibility) == [r.HIDDEN, r.VISIBLE]
    assert r.u[1] == pytest.approx(uv[1, 0], abs=0.01)
    assert not call(PixelsTo3D, 'pixels_to_3d', PixelsTo3D.Request(camera='nope')).success

    # The client library gives the same answer without a service call.
    hit = client.volume.pixel_to_3d(*uv[0], client.camera('front')[0])
    assert hit.point[0, 0] == pytest.approx(10.0, abs=0.21)
    for n in (node, other):
        n.destroy_node()
