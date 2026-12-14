"""The experiment's car driver (experiments/container/follower.py) drives like a car."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'experiments', 'container'))
from follower import Follower  # noqa: E402


def lane():
    """Points 1 m apart: 40 m east, a 90 deg left bend (radius 10 m), 40 m north, a 90 deg right bend
    (radius 7 m), then east for good."""
    x, y, h = 0.0, 0.0, 0.0
    def go(length, radius=None, left=True):
        nonlocal x, y, h
        steps = int(round(length))
        turn = (math.pi / 2) / steps if radius else 0.0   # bends are exactly 90 degrees
        for _ in range(steps):
            h += turn if left else -turn
            x += math.cos(h)
            y += math.sin(h)
            yield (x, y, 0.0, 0.0, 0.0)
    yield from go(40)
    yield from go(10 * math.pi / 2, 10, True)
    yield from go(40)
    yield from go(7 * math.pi / 2, 7, False)
    while True:
        yield from go(1)


def drive(seconds, dt=0.2):
    points = lane()
    f = Follower(lambda: next(points), 0.0, 0.0, 0.0)
    log = []
    for _ in range(int(seconds / dt)):
        f.step(dt)
        log.append((f.x, f.y, f.yaw, f.yaw_rate, f.v, f.cross_track()))
    return f, log


def test_turn_rate_never_jumps():
    f, log = drive(60)
    dt = 0.2
    limit = f.yaw_accel * dt + 1e-9
    jumps = [abs(b[3] - a[3]) for a, b in zip(log, log[1:])]
    assert max(jumps) <= limit                      # never more than 18 deg/s change per 0.2 s step
    assert max(abs(r[3]) for r in log) <= f.max_yaw_rate + 1e-9


def test_stays_on_the_lane_and_comes_out_heading_east():
    f, log = drive(60)
    # Stays well inside the lane (~3.5 m wide): pure pursuit cuts corners by ~0.5 m, and the lane
    # points are 1 m apart, so ~0.2 m of this is just the spacing.
    assert max(r[5] for r in log[10:]) < 1.0
    assert abs(math.degrees(log[-1][2])) < 3          # left bend then right bend: heading east again
    assert f.distance > 150


def test_slows_for_corners():
    f, log = drive(60)
    assert abs(max(r[4] for r in log) - f.max_speed) < 1e-6          # full speed on the straights
    turning = [r[4] for r in log if abs(math.degrees(r[3])) > 10]     # while turning > 10 deg/s
    # Mid-corner speed for 2 m/s^2 sideways: radius 7 m -> 3.74 m/s (it's still speeding up or
    # slowing down at the start and end of a bend, so the top of that range is higher).
    assert turning and abs(min(turning) - math.sqrt(2.0 * 7)) < 0.05
    assert max(turning) < 0.9 * f.max_speed
