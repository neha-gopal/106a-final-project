"""The three motions every drive and push is made of (plan Sections 5 and 7).

Each one is given the robot's odometry pose every control tick and returns
(v, w), the forward speed and turn rate to send. It sets done when finished.
All poses here are in the odom frame, which is smooth (no AMCL jumps).
"""
import math

from maze_pusher import settings
from maze_pusher.geometry import wrap

MAX_V = 0.22


class Turn:
    """Turn in place to a heading: w = k_theta * wrap(heading - theta), at most TURN_RATE."""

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
    """Drive base_link from start to end along a straight line (the Lab 8 point-offset law).

    The tracked point p sits a distance l ahead of base_link. Its desired
    position p_d slides along the line at the given speed and stops l past
    end, so base_link stops at end. The control law
        [v, w] = A(theta)^-1 (p_d_dot + k (p_d - p))
    makes the error p_d - p shrink like e^(-k t).
    """

    def __init__(self, start, end, speed):
        self.start, self.end, self.speed = start, end, speed
        dx, dy = end[0] - start[0], end[1] - start[1]
        self.length = math.hypot(dx, dy)
        self.dir = (dx / self.length, dy / self.length) if self.length > 1e-9 else (1.0, 0.0)
        self.s = 0.0          # how far p_d has moved along the line
        self.done = self.length < 0.003

    def progress(self, pose):
        """How far base_link has come along the line."""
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
        v = max(v, settings.MIN_DRIVE_SPEED)  # the real robot rounds tiny speeds to 0 and would never arrive
        w = max(-settings.MAX_TURN_RATE, min(settings.MAX_TURN_RATE, w))
        return v, w


class BackUp:
    """Back straight up by distance, holding the heading: v < 0, w = k_theta * wrap(theta0 - theta).

    The point-offset law is unstable driving backward, so it is not used here.
    The camera faces forward, so backing up is the one move the robot makes
    blind. wall_behind() asks the LiDAR, and the back-up ends early if it says yes.

    heading (odom frame) is the heading to hold; it defaults to the one at the
    start. After a push, the mission passes the corridor's own direction: a
    push can end a few degrees off it, and backing up that crooked in a narrow
    corridor drifts toward a side wall, which then counts as "behind" and
    stops the back-up before the camera is far enough back to see the box.
    """

    def __init__(self, start, distance, wall_behind=lambda: False, heading=None):
        self.start, self.distance, self.wall_behind = start, distance, wall_behind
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
    """How far behind the robot's back the nearest point is that it would back into.

    points are (x, y) in the base_link frame. Only points behind the back and
    inside the strip the body sweeps when it backs straight (its width plus
    side meters a side) count. No such point means nothing is behind: infinity.
    Boxes are lower than the LiDAR, so this only ever sees walls.
    """
    half = settings.BODY_HALF_WIDTH + side
    return min((-x - settings.BODY_BACK for x, y in points if x < -settings.BODY_BACK and abs(y) < half),
               default=math.inf)


class Wait:
    """Stand still for a while (to collect tag detections)."""

    def __init__(self, seconds):
        self.left = seconds
        self.done = seconds <= 0

    def step(self, pose, dt):
        self.left -= dt
        self.done = self.left <= 0
        return 0.0, 0.0
