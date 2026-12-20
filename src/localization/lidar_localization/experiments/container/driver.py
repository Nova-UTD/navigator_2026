"""Drive the bridge's car ('hero') around the town, for the localization experiments.

Runs inside the carla_bridge container (next to follower.py) while the bridge is running, and
must keep running (Ctrl-C stops the car):
    python3 driver.py <carla_port> [seed] [max_speed_m_s]

The car follows the lane like a car does (follower.py): it steers toward a point ahead, its turn
rate changes gradually, and it slows for corners. It takes a random road at each junction (the
seed makes the route repeatable). The car's physics is off and its pose is set every simulator
step, so it can't crash or get stuck.

Why not CARLA's own autopilot (the traffic manager): the bridge runs CARLA in synchronous mode
and does the ticking, so a synchronous traffic manager here never steps (the car doesn't move),
and an asynchronous one steers out of step with the 0.2 s ticks and drives into buildings.
"""
import math
import os
import random
import sys

import carla

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from follower import Follower  # noqa: E402

args = sys.argv[1:]
port = int(args[0]) if args else 2000
seed = int(args[1]) if len(args) > 1 else 0
max_speed = float(args[2]) if len(args) > 2 else 6.0  # m/s

client = carla.Client('localhost', port)
client.set_timeout(20.0)
world = client.get_world()
carla_map = world.get_map()
# The bridge runs CARLA in synchronous mode: a new client only sees the actors after the
# next tick, so wait for one before looking for the car.
hero = None
for _ in range(60):
    world.wait_for_tick(10.0)
    heroes = [a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'hero']
    if heroes:
        hero = heroes[0]
        break
if hero is None:
    sys.exit('No vehicle with role_name "hero": is the bridge running?')

dt = world.get_settings().fixed_delta_seconds or 0.05
rng = random.Random(seed)
start = hero.get_transform()
lane = {'wp': carla_map.get_waypoint(start.location, project_to_road=True, lane_type=carla.LaneType.Driving)}
# Height of the car's origin above the road, from where it settled at spawn (kept sane).
z_offset = min(max(start.location.z - lane['wp'].transform.location.z, 0.0), 0.5)


def next_point():
    """The next lane point, 1 m further on; a random road at a junction."""
    options = lane['wp'].next(1.0)
    if not options:  # dead end: carry on in the next lane over
        options = [lane['wp'].get_left_lane() or lane['wp']]
    lane['wp'] = rng.choice(options) if len(options) > 1 else options[0]
    t = lane['wp'].transform
    return t.location.x, t.location.y, t.location.z, t.rotation.pitch, t.rotation.roll


follower = Follower(next_point, start.location.x, start.location.y, math.radians(start.rotation.yaw),
                    max_speed=max_speed)
hero.set_simulate_physics(False)
print(f'Driving hero (id {hero.id}) along the lanes, up to {max_speed:g} m/s, slowing for corners, '
      f'seed {seed}. Ctrl-C to stop.', flush=True)

ticks, next_log = 0, 30.0
try:
    while True:
        world.wait_for_tick(10.0)
        x, y, z, yaw, pitch, roll = follower.step(dt)
        off = follower.cross_track()
        if off > 3.0:  # shouldn't happen; put it back on the lane if it does
            p = follower.path[0]
            follower.x, follower.y = p[0], p[1]
            x, y = p[0], p[1]
            print(f'  (car was {off:.1f} m off the lane: put back on it)', flush=True)
        hero.set_transform(carla.Transform(carla.Location(x, y, z + z_offset),
                                           carla.Rotation(pitch=pitch, yaw=math.degrees(yaw), roll=roll)))
        ticks += 1
        if ticks * dt >= next_log:  # every 30 s of sim time
            next_log += 30.0
            print(f'  {follower.distance:7.0f} m driven, now at x {x:.0f} y {-y:.0f} (ROS map frame), '
                  f'{follower.v:.1f} m/s', flush=True)
except KeyboardInterrupt:
    pass
finally:
    try:
        hero.set_simulate_physics(True)
    except RuntimeError:
        pass
    print(f'Stopped after {follower.distance:.0f} m.', flush=True)
