"""A small 2D simulator of our TurtleBot3 Burger pushing boxes in the maze.

This is not Gazebo. It models only what our code needs: driving, bumping into
walls, pushing boxes, wheel odometry, an AMCL-style map pose, and ArUco tag
detections. Units are meters, seconds, and radians. The map frame has its
origin at the center of the start cell, with x pointing east and y north.

The numbers in CAPITALS are starting guesses. Replace them with what we
measure on the real robot in Session 1.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

import maze
from geometry import (contact_point, cross, overlap, rectangle, segment_hits_polygon,
                      transform, wrap)

DT = 0.02  # seconds per physics step

# TurtleBot3 Burger
MAX_V = 0.22                     # m/s
MAX_W = 2.84                     # rad/s
MAX_ACCEL = 1.0                  # m/s^2
MAX_ALPHA = 5.0                  # rad/s^2
BODY = rectangle(-0.098, 0.040, -0.089, 0.089)  # footprint around base_link; the front is 4 cm ahead

# Camera
CAMERA_X = 0.115                 # how far ahead of base_link (Lab 4's placeholder; measure it)
CAMERA_MOUNT = rectangle(0.040, CAMERA_X + 0.01, -0.02, 0.02)  # hits walls, passes over the low boxes
CAMERA_FOV = math.radians(60)    # horizontal field of view
TAG_RANGE = (0.15, 1.0)          # tags read reliably between these distances from the camera
TAG_MAX_ANGLE = math.radians(65) # tags seen more edge-on than this are missed
BLUR_TURN_RATE = 0.6             # turning faster than this (rad/s) blurs the image
CAMERA_RATE = 10                 # images per second

# Boxes and pushing
BOX_SIZE = 0.20
PUSH_SLIP = 0.03                 # while pushing, the robot really moves 3% less than odometry says
SPIN = 1.0                       # how fast an off-center contact turns the box
ROTATION_NOISE = math.radians(2) # random turn per 10 cm of pushing (uneven floor)

# Sensor noise
ODOM_SCALE_STD = 0.01            # odometry distance and turn errors (fixed for a run)
AMCL_XY_STD = 0.015
AMCL_THETA_STD = math.radians(1)
TAG_XY_STD = 0.01                # per meter of distance to the tag
TAG_YAW_STD = math.radians(2)    # grows when a tag is seen head-on

WALL_THICKNESS = 0.01


@dataclass
class Pose:
    x: float
    y: float
    theta: float


@dataclass
class TagDetection:
    """One tag seen in one camera image, already in the map frame.

    This is what /aruco_markers gives after TF moves the tag into the map
    frame (as in Lab 4). yaw is the direction the tag's z axis points (out of
    the tag, toward the camera), flattened onto the floor.
    """
    id: int
    x: float
    y: float
    yaw: float
    stamp: float


@dataclass
class Box:
    name: str
    x: float
    y: float
    psi: float   # rotation about the vertical
    tags: tuple  # tag IDs on the box's +x, +y, -x, -y sides

    def polygon(self):
        h = BOX_SIZE / 2
        return transform(rectangle(-h, h, -h, h), self.x, self.y, self.psi)

    def faces(self):
        """Yield (tag id, tag center x, tag center y, direction the tag faces)."""
        for k, tag in enumerate(self.tags):
            a = self.psi + k * math.pi / 2
            yield tag, self.x + BOX_SIZE / 2 * math.cos(a), self.y + BOX_SIZE / 2 * math.sin(a), a


def advance(pose, distance, turn):
    """Drive a pose forward by distance while turning by turn."""
    heading = pose.theta + turn / 2
    return Pose(pose.x + distance * math.cos(heading), pose.y + distance * math.sin(heading),
                wrap(pose.theta + turn))


def wall_polygon(a, b):
    (xa, ya), (xb, yb) = maze.corner_point(a), maze.corner_point(b)
    t = WALL_THICKNESS / 2
    return rectangle(min(xa, xb) - t, max(xa, xb) + t, min(ya, yb) - t, max(ya, yb) + t)


class MazeSim:
    """The whole simulated world. See sim/README.md for how to use it."""

    def __init__(self, layout="L1", seed=0):
        self.rng = np.random.default_rng(seed)
        self.layout = layout
        self.time = 0.0
        x0, y0 = maze.cell_center(maze.START)
        self.robot = Pose(x0, y0, 0.0)        # true pose; our code never gets to read this
        self.odom_origin = Pose(x0, y0, 0.0)  # where the odom frame started in the map
        self.v = 0.0                          # speeds the wheels are really doing
        self.w = 0.0
        self.pushing = False
        self.stuck = False
        self.walls = [wall_polygon(a, b) for a, b in maze.WALLS]
        self.boxes = {}
        setup = maze.LAYOUTS[layout]
        for name, tags in (("block", maze.BLOCK_TAGS), ("obstacle", maze.OBSTACLE_TAGS)):
            if setup[name] is not None:
                x, y = maze.cell_center(setup[name])
                self.boxes[name] = Box(name, x, y, 0.0, tags)
        self.last_image = []                  # tags in the latest image, for the viewer
        self._cmd = (0.0, 0.0)
        self._odom = Pose(0.0, 0.0, 0.0)
        self._odom_scale = 1 + self.rng.normal(0, ODOM_SCALE_STD, size=2)
        self._amcl_error = np.zeros(3)
        self._next_amcl = 0.0
        self._next_image = 0.0
        self._unread = []

    # ---- What our code uses (each one stands for a ROS topic) ----

    def cmd_vel(self, v, w):
        """Set forward speed (m/s) and turn rate (rad/s), like publishing /cmd_vel."""
        self._cmd = (float(np.clip(v, -MAX_V, MAX_V)), float(np.clip(w, -MAX_W, MAX_W)))

    def step(self, seconds=DT):
        """Run the world forward."""
        for _ in range(max(1, round(seconds / DT))):
            self.time += DT
            self._physics()
            self._sensors()

    def odom(self):
        """Wheel odometry in the odom frame, which starts at (0, 0, 0), like /odom."""
        return replace(self._odom)

    def amcl_pose(self):
        """Robot pose in the map frame with AMCL-like error, like /amcl_pose."""
        e = self._amcl_error
        return Pose(self.robot.x + e[0], self.robot.y + e[1], wrap(self.robot.theta + e[2]))

    def tag_detections(self):
        """Tags seen since the last call, oldest first, like /aruco_markers moved into the map frame."""
        unread, self._unread = self._unread, []
        return unread

    # ---- Truth and setup (for tests, grading, and plots only) ----

    def block_error(self):
        """Distance from the block's center to the target cell's center."""
        tx, ty = maze.cell_center(maze.TARGET)
        block = self.boxes["block"]
        return math.hypot(block.x - tx, block.y - ty)

    def place_robot(self, x, y, theta):
        """Pick the robot up and put it down somewhere else. Odometry doesn't notice."""
        self.robot = Pose(x, y, theta)

    def place_box(self, name, x, y, psi=0.0):
        """Move a box by hand, like the nudge test."""
        self.boxes[name] = replace(self.boxes[name], x=x, y=y, psi=psi)

    # ---- Inside the simulator ----

    def _physics(self):
        v_cmd, w_cmd = self._cmd
        self.v += float(np.clip(v_cmd - self.v, -MAX_ACCEL * DT, MAX_ACCEL * DT))
        self.w += float(np.clip(w_cmd - self.w, -MAX_ALPHA * DT, MAX_ALPHA * DT))

        # Odometry counts what the wheels turned, even if the robot slips or is stuck.
        scale_v, scale_w = self._odom_scale
        self._odom = advance(self._odom, self.v * scale_v * DT, self.w * scale_w * DT)

        slip = 1 - PUSH_SLIP if self.pushing else 1.0
        moved = self._try_move(advance(self.robot, self.v * slip * DT, self.w * DT))
        self.stuck = not moved and (abs(self.v) > 1e-3 or abs(self.w) > 1e-3)

    def _try_move(self, new):
        body = transform(BODY, new.x, new.y, new.theta)
        mount = transform(CAMERA_MOUNT, new.x, new.y, new.theta)
        if any(overlap(wall, body) is not None or overlap(wall, mount) is not None
               for wall in self.walls):
            return False
        moved = {}
        for name, box in self.boxes.items():
            push = overlap(body, box.polygon())
            if push is None:
                continue
            pushed = self._pushed(box, push, body)
            poly = pushed.polygon()
            if any(overlap(wall, poly) is not None for wall in self.walls):
                return False
            if any(overlap(other.polygon(), poly) is not None
                   for other_name, other in self.boxes.items() if other_name != name):
                return False
            moved[name] = pushed
        self.robot = new
        self.boxes.update(moved)
        self.pushing = bool(moved)
        return True

    def _pushed(self, box, push, body):
        """Where a box ends up when the robot shoves it by the vector push.

        The box slides straight out of the robot and turns about its center
        if the contact is to one side of it. With the robot's flat front on a
        face, the contact jumps to the other side as soon as the box tilts, so
        the box squares up and stays straight, as long as the front covers the
        middle of the face. Push farther off-center than that and it spins.
        """
        distance = float(np.hypot(*push))
        direction = push / distance
        center = np.array([box.x, box.y])
        contact = contact_point(body, box.polygon(), center - direction * BOX_SIZE / 2)
        offset = cross(direction, contact - center)  # sideways distance from the center line
        turn = -SPIN * offset * distance / (BOX_SIZE / 2) ** 2
        turn += self.rng.normal(0, ROTATION_NOISE * math.sqrt(distance / 0.10))
        return Box(box.name, box.x + push[0], box.y + push[1], box.psi + turn, box.tags)

    def _sensors(self):
        if self.time >= self._next_amcl:
            self._next_amcl += 0.5
            noise = self.rng.normal(0, [AMCL_XY_STD, AMCL_XY_STD, AMCL_THETA_STD])
            self._amcl_error = 0.8 * self._amcl_error + 0.6 * noise  # error drifts slowly
        if self.time >= self._next_image:
            self._next_image += 1.0 / CAMERA_RATE
            self.last_image = self._take_image()
            self._unread.extend(self.last_image)

    def _take_image(self):
        if abs(self.w) > BLUR_TURN_RATE:
            return []
        r = self.robot
        camera = np.array([r.x + CAMERA_X * math.cos(r.theta), r.y + CAMERA_X * math.sin(r.theta)])
        believed = self.amcl_pose()  # our code only knows where the robot is through AMCL
        obstacles = self.walls + [b.polygon() for b in self.boxes.values()]
        seen = []
        for box in self.boxes.values():
            for tag, tx, ty, facing in box.faces():
                to_tag = np.array([tx, ty]) - camera
                distance = float(np.hypot(*to_tag))
                bearing = wrap(math.atan2(to_tag[1], to_tag[0]) - r.theta)
                view = wrap(facing - math.atan2(-to_tag[1], -to_tag[0]))
                if not TAG_RANGE[0] <= distance <= TAG_RANGE[1]:
                    continue
                if abs(bearing) > CAMERA_FOV / 2 or abs(view) > TAG_MAX_ANGLE:
                    continue
                just_in_front = np.array([tx + 0.01 * math.cos(facing), ty + 0.01 * math.sin(facing)])
                if any(segment_hits_polygon(camera, just_in_front, p) for p in obstacles):
                    continue
                seen.append(self._measure(tag, tx, ty, facing, distance, view, believed))
        return seen

    def _measure(self, tag, tx, ty, facing, distance, view, believed):
        r = self.robot
        c, s = math.cos(r.theta), math.sin(r.theta)
        dx, dy = tx - r.x, ty - r.y
        # The tag relative to the robot, as the camera sees it, with noise.
        forward = c * dx + s * dy + self.rng.normal(0, TAG_XY_STD * distance)
        left = -s * dx + c * dy + self.rng.normal(0, TAG_XY_STD * distance)
        yaw = facing - r.theta + self.rng.normal(0, TAG_YAW_STD * (1 + 2 * math.cos(view)))
        # Moved into the map frame using the pose our code believes (AMCL), like TF does.
        c, s = math.cos(believed.theta), math.sin(believed.theta)
        return TagDetection(tag, believed.x + c * forward - s * left,
                            believed.y + s * forward + c * left,
                            wrap(believed.theta + yaw), self.time)
