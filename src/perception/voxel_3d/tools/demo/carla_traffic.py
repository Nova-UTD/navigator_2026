# Package:   voxel_3d
# Filename:  carla_traffic.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Drives the ego on autopilot among traffic, and logs where everything really is."""
import json
import random
import sys
import time

import carla

out, seconds = sys.argv[1], float(sys.argv[2])
random.seed(7)
client = carla.Client('localhost', 2057)
client.set_timeout(60)
hero = None
while hero is None:
    world = client.get_world()
    hero = next((a for a in world.get_actors().filter('vehicle.*')
                 if a.attributes.get('role_name') == 'hero'), None)
    time.sleep(1)
tm = client.get_trafficmanager(8057)
# The bridge steps the simulator, so the traffic manager must not wait for us to do it.
tm.set_synchronous_mode(False)
tm.set_random_device_seed(7)
lib, made = world.get_blueprint_library(), []
points = world.get_map().get_spawn_points()
random.shuffle(points)
cars = [b for b in lib.filter('vehicle.*') if int(b.get_attribute('number_of_wheels')) == 4]
for p in points[:45]:
    if p.location.distance(hero.get_location()) > 8:
        a = world.try_spawn_actor(random.choice(cars), p)
        if a:
            a.set_autopilot(True, 8057)
            made.append(a)
walkers = []
for _ in range(60):
    where = world.get_random_location_from_navigation()
    if where:
        a = world.try_spawn_actor(random.choice(lib.filter('walker.pedestrian.*')),
                                  carla.Transform(where))
        if a:
            walkers.append(a)
time.sleep(1)
controls = []
for w in walkers:
    c = world.try_spawn_actor(lib.find('controller.ai.walker'), carla.Transform(), w)
    if c:
        controls.append(c)
time.sleep(1)
for c in controls:
    c.start()
    c.go_to_location(world.get_random_location_from_navigation())
    c.set_max_speed(1.4)
hero.set_autopilot(True, 8057)
tm.ignore_lights_percentage(hero, 100)
print('cars', len(made), 'walkers', len(walkers), flush=True)

boxes = {a.id: a for a in made + walkers + [hero]}
log = open(out, 'w')


def tick(snap):
    row = {'t': snap.timestamp.elapsed_seconds, 'actors': []}
    for i, a in boxes.items():
        s = snap.find(i)
        if s:
            t, b = s.get_transform(), a.bounding_box
            row['actors'].append([
                a.type_id, i == hero.id, t.location.x, t.location.y, t.location.z,
                t.rotation.roll, t.rotation.pitch, t.rotation.yaw, b.location.x, b.location.y,
                b.location.z, b.extent.x, b.extent.y, b.extent.z])
    log.write(json.dumps(row) + '\n')


handle = world.on_tick(tick)
try:
    time.sleep(seconds)
finally:
    world.remove_on_tick(handle)
    log.close()
    for c in controls:
        c.stop()
    client.apply_batch([carla.command.DestroyActor(a) for a in controls + walkers + made])
