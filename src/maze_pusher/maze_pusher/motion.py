"""Basic motions: Turn, Straight, BackUp, Wait.

step(pose, dt) takes the odom pose and returns (v, w). We use odom here
since it's smooth (no AMCL jumps).
"""
import math

from maze_pusher import settings
from maze_pusher.geometry import wrap

MAX_V = 0.22  # m/s, Burger top speed


class Turn:
    """Turn in place to a heading. w = K_TURN * wrap(heading - theta), capped at TURN_RATE."""

    def __init__(self, heading):
        self.heading = heading
        self.done = False
        self._settled = 0

    def step(self, pose, dt):
        error = wrap(self.heading - pose.theta)
        if abs(error) < math.radians(settings.TURN_TOLERANCE_DEG):
            self._settled += 1
            if self._settled >= 3:
                self.done = True
            return 0.0, 0.0
        self._settled = 0
        w = settings.K_TURN * error
        w = math.copysign(min(max(abs(w), settings.MIN_TURN_RATE), settings.TURN_RATE), w)
        return 0.0, w


class Straight:
    """Drive base_link from start to end with the point-offset controller from Lab 8.

    p is a point l ahead of base_link. p_d slides along the line and stops l past end.
        [v, w] = A(theta)^-1 (p_d_dot + k (p_d - p))
    """

    def __init__(self, start, end, speed):
        self.start, self.end, self.speed = start, end, speed
        dx, dy = end[0] - start[0], end[1] - start[1]
        self.length = math.hypot(dx, dy)
        self.dir = (dx / self.length, dy / self.length) if self.length > 1e-9 else (1.0, 0.0)
        self.s = 0.0          # distance p_d has moved along the line
        self.done = self.length < 0.003

    def progress(self, pose):
        """Distance base_link has traveled along the line."""
        return (pose.x - self.start[0]) * self.dir[0] + (pose.y - self.start[1]) * self.dir[1]

    def step(self, pose, dt):
        if self.done or self.progress(pose) >= self.length - 0.003:
            self.done = True
            return 0.0, 0.0
        l, k = settings.OFFSET_L, settings.K_POINT
        moving = self.s < self.length
        self.s = min(self.s + self.speed * dt, self.length)
        pd = (self.start[0] + (self.s + l) * self.dir[0], self.start[1] + (self.s + l) * self.dir[1])
        pd_dot = (self.speed * self.dir[0], self.speed * self.dir[1]) if moving else (0.0, 0.0)
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        p = (pose.x + l * c, pose.y + l * s)
        ux = pd_dot[0] + k * (pd[0] - p[0])
        uy = pd_dot[1] + k * (pd[1] - p[1])
        v = c * ux + s * uy
        w = (-s * ux + c * uy) / l
        v = min(max(v, 0.0), min(MAX_V, 1.5 * self.speed))
        v = max(v, settings.MIN_DRIVE_SPEED)  # robot rounds tiny speeds to 0
        w = max(-settings.MAX_TURN_RATE, min(settings.MAX_TURN_RATE, w))
        return v, w


class BackUp:
    """Back up a distance while holding a heading (odom). Stops early if wall_behind() is True.

    Uses heading control only, since the point-offset law is unstable in reverse.
    """

    def __init__(self, start, distance, wall_behind=lambda: False, heading=None):
        self.start, self.distance, self.wall_behind = start, distance, wall_behind
        # after a push the mission passes the corridor heading, so a slightly crooked
        # push doesn't make us drift into a side wall while backing up
        self.heading = start.theta if heading is None else heading
        self.done = distance <= 0

    def step(self, pose, dt):
        travelled = math.hypot(pose.x - self.start.x, pose.y - self.start.y)
        if self.done or travelled >= self.distance or self.wall_behind():
            self.done = True
            return 0.0, 0.0
        w = settings.K_TURN * wrap(self.heading - pose.theta)
        return -settings.BACKUP_SPEED, max(-settings.MAX_TURN_RATE, min(settings.MAX_TURN_RATE, w))


def rear_gap(points, side=0.02):
    """Gap from the robot's back to the nearest point it would back into, or inf.

    points are (x, y) in base_link. Only points in the strip the body sweeps
    (half width + side) count. Boxes are below the LiDAR, so this only sees walls.
    """
    half = settings.BODY_HALF_WIDTH + side
    return min((-x - settings.BODY_BACK for x, y in points if x < -settings.BODY_BACK and abs(y) < half),
               default=math.inf)


class Wait:
    """Stand still for some seconds (to collect tag detections)."""

    def __init__(self, seconds):
        self.left = seconds
        self.done = seconds <= 0

    def step(self, pose, dt):
        self.left -= dt
        self.done = self.left <= 0
        return 0.0, 0.0
