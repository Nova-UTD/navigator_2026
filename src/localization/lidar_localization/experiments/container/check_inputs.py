"""Check the experiment inputs are live (runs inside the navigator container).

    check_inputs.py [--expect-town Town05] [--move-seconds 20]
    check_inputs.py --town-only        # just print the loaded town: "TOWN Carla/Maps/Town05"

Waits for the town (/carla/world_info), a scan on the lidar topic, and tf map -> car and
car -> lidar. With --move-seconds, also checks the car moves. Exit code 0 = all good.
"""
import argparse
import math
import sys
import time

import rclpy
from carla_msgs.msg import CarlaWorldInfo
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

p = argparse.ArgumentParser()
p.add_argument('--lidar-topic', default='/carla/hero/lidar')
p.add_argument('--vehicle-frame', default='hero')
p.add_argument('--map-frame', default='map')
p.add_argument('--timeout', type=float, default=60.0)
p.add_argument('--town-only', action='store_true')
p.add_argument('--expect-town', default='')
p.add_argument('--move-seconds', type=float, default=0.0)
p.add_argument('--min-move-m', type=float, default=5.0)
a = p.parse_args()

rclpy.init()
node = Node('localization_experiment_check')
tf = Buffer()
TransformListener(tf, node)
scans, towns = [], []
node.create_subscription(PointCloud2, a.lidar_topic, lambda m: scans.append(m), qos_profile_sensor_data)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
for qos in (latched, 1):  # the bridge publishes the town once; catch it whichever QoS it uses
    node.create_subscription(CarlaWorldInfo, '/carla/world_info', lambda m: towns.append(m.map_name), qos)


def spin_until(cond, seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if cond():
            return True
    return False


def lookup(target, source):
    try:
        return tf.lookup_transform(target, source, Time())
    except TransformException:
        return None


def fail(msg):
    print(f'FAIL {msg}', flush=True)
    sys.exit(1)


# The town.
if not spin_until(lambda: towns, a.timeout if (a.town_only or a.expect_town) else 5.0):
    if a.town_only or a.expect_town:
        fail('no /carla/world_info from the bridge (is ros2 launch launch.carla_interface.py running?)')
else:
    town = towns[-1]
    if a.town_only:
        print(f'TOWN {town}', flush=True)
        sys.exit(0)
    if a.expect_town and town.split('/')[-1].lower() != a.expect_town.lower():
        fail(f'CARLA has {town} loaded, expected {a.expect_town}')
    print(f'OK   town {town}', flush=True)

# The lidar.
if not spin_until(lambda: len(scans) > 0, a.timeout):
    fail(f'no scan on {a.lidar_topic} within {a.timeout:.0f} s')
first = time.time()
spin_until(lambda: False, 3.0)
rate = len(scans) / max(time.time() - first, 1e-3)
frame = scans[-1].header.frame_id
print(f'OK   lidar {a.lidar_topic}: frame {frame}, ~{rate:.1f} Hz, {scans[-1].width * scans[-1].height} points',
      flush=True)

# The mount and the true pose.
if not spin_until(lambda: lookup(a.vehicle_frame, frame) is not None, a.timeout):
    fail(f'no tf {a.vehicle_frame} <- {frame} (lidar mount)')
m = lookup(a.vehicle_frame, frame).transform.translation
print(f'OK   lidar mount {a.vehicle_frame} <- {frame}: x {m.x:.2f} y {m.y:.2f} z {m.z:.2f}', flush=True)
if not spin_until(lambda: lookup(a.map_frame, a.vehicle_frame) is not None, a.timeout):
    fail(f'no tf {a.map_frame} <- {a.vehicle_frame} (true pose)')
t0 = lookup(a.map_frame, a.vehicle_frame).transform.translation
print(f'OK   true pose {a.map_frame} <- {a.vehicle_frame}: x {t0.x:.1f} y {t0.y:.1f}', flush=True)

# The car moves.
if a.move_seconds > 0:
    spin_until(lambda: False, a.move_seconds)
    t1 = lookup(a.map_frame, a.vehicle_frame).transform.translation
    moved = math.hypot(t1.x - t0.x, t1.y - t0.y)
    if moved < a.min_move_m:
        fail(f'car moved only {moved:.1f} m in {a.move_seconds:.0f} s')
    print(f'OK   car moved {moved:.1f} m in {a.move_seconds:.0f} s', flush=True)
node.destroy_node()
rclpy.shutdown()
