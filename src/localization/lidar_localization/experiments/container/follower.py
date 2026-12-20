"""Drive along a lane like a car does: the steering logic of driver.py, without CARLA (so it can be tested).

Why not just put the car on the next lane point each step: the car's heading then snaps
between turning and straight (58 deg/s to 0 in one 0.2 s step at a corner exit). A real car
can't do that, and KISS-ICP, which predicts each scan from the last step's motion, locked onto
a phantom turn there and broke the mapping drive.

Here the car follows the lane with pure pursuit (steer toward a point a few metres ahead),
its turn rate can only change gradually, and it slows for corners and speeds up gently.
Pure Python, standard library only (it runs in the bridge container).
"""

import math


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Follower:
    def __init__(self, next_point, x, y, yaw, max_speed=6.0, lateral_accel=2.0, accel=1.5,
                 yaw_accel_deg=90.0, max_yaw_rate_deg=45.0, lookahead_min=4.0, lookahead_time=1.0):
        """next_point(): the next lane point, about 1 m further along: (x, y, z, pitch_deg, roll_deg).
        x, y, yaw (rad): where the car starts. It starts standing still."""
        self.next_point = next_point
        self.x, self.y, self.yaw = x, y, yaw
        self.v, self.yaw_rate = 0.0, 0.0
        self.max_speed = max_speed
        self.lateral_accel = lateral_accel     # m/s^2 allowed in a turn: sets the corner speed
        self.accel = accel                     # m/s^2, speeding up and slowing down
        self.yaw_accel = math.radians(yaw_accel_deg)    # how fast the turn rate may change (rad/s^2)
        self.max_yaw_rate = math.radians(max_yaw_rate_deg)
        self.lookahead_min, self.lookahead_time = lookahead_min, lookahead_time
        self.path = []      # lane points ahead: (x, y, z, pitch, roll)
        self.distance = 0.0

    def _fill(self, metres=40):
        while len(self.path) < metres:
            self.path.append(self.next_point())

    def _drop_passed(self):
        # Points behind the car (more than 90 degrees off its heading) are done with.
        while len(self.path) > 2:
            px, py = self.path[0][0], self.path[0][1]
            ahead = math.cos(self.yaw) * (px - self.x) + math.sin(self.yaw) * (py - self.y)
            if ahead > 0:
                break
            self.path.pop(0)

    def _curvature_ahead(self, metres=15):
        """The sharpest bend in the next `metres` of lane (1/m)."""
        pts = self.path[:metres + 2]
        worst = 0.0
        for a, b, c in zip(pts, pts[1:], pts[2:]):
            h1 = math.atan2(b[1] - a[1], b[0] - a[0])
            h2 = math.atan2(c[1] - b[1], c[0] - b[0])
            ds = max(math.hypot(c[0] - b[0], c[1] - b[1]), 1e-3)
            worst = max(worst, abs(wrap(h2 - h1)) / ds)
        return worst

    def cross_track(self):
        """Distance from the car to the nearest lane point (m)."""
        return min(math.hypot(p[0] - self.x, p[1] - self.y) for p in self.path[:10])

    def step(self, dt):
        """Advance dt seconds. Returns the new pose: (x, y, z, yaw_rad, pitch_deg, roll_deg)."""
        self._fill()
        self._drop_passed()
        self._fill()
        # Speed: slow enough for the sharpest bend coming up, changing gently.
        kappa = self._curvature_ahead()
        target_v = min(self.max_speed, math.sqrt(self.lateral_accel / kappa)) if kappa > 1e-4 else self.max_speed
        self.v += max(-self.accel * dt, min(self.accel * dt, target_v - self.v))
        # Steering: pure pursuit toward a point ahead on the lane.
        lookahead = max(self.lookahead_min, self.v * self.lookahead_time)
        target = next((p for p in self.path if math.hypot(p[0] - self.x, p[1] - self.y) >= lookahead),
                      self.path[-1])
        alpha = wrap(math.atan2(target[1] - self.y, target[0] - self.x) - self.yaw)
        wanted = self.v * 2.0 * math.sin(alpha) / lookahead
        change = max(-self.yaw_accel * dt, min(self.yaw_accel * dt, wanted - self.yaw_rate))
        self.yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, self.yaw_rate + change))
        # Move.
        self.yaw = wrap(self.yaw + self.yaw_rate * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.distance += self.v * dt
        near = min(self.path[:10], key=lambda p: math.hypot(p[0] - self.x, p[1] - self.y))
        return self.x, self.y, near[2], self.yaw, near[3], near[4]
