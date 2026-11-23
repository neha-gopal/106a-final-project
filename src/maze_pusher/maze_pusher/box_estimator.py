"""Box estimator: tag detections to a box center, rotation, and cell (plan Section 5).

Each detection is one tag seen in one image, already in the map frame:
its center (x, y) and yaw, the direction the tag's z axis points (out of the
box side, toward the camera) flattened onto the floor. The box center is half
a box behind the tag, along that axis. Taking the median of about 10 fresh
detections smooths out the wobble of a single one and ignores a bad one.
"""
import math
import statistics
from collections import namedtuple

from maze_pusher import maze, settings
from maze_pusher.geometry import Pose, wrap90

TagDetection = namedtuple("TagDetection", "id x y yaw stamp")
BoxEstimate = namedtuple("BoxEstimate", "x y psi cell count")  # grid frame


def box_center(detection):
    """Where one detection puts the box center and rotation, grid frame."""
    tag = maze.map_to_grid(Pose(detection.x, detection.y, detection.yaw))
    half = settings.BOX_SIZE / 2
    return tag.x - half * math.cos(tag.theta), tag.y - half * math.sin(tag.theta), wrap90(tag.theta)


def estimate(detections, tag_id, since=-math.inf, min_count=1):
    """Average the detections of one box seen at or after time since. None if too few."""
    centers = [box_center(d) for d in detections if d.id == tag_id and d.stamp >= since]
    if len(centers) < min_count or not centers:
        return None
    x = statistics.median(c[0] for c in centers)
    y = statistics.median(c[1] for c in centers)
    # A square looks the same every 90 degrees, so average 4 * psi as an angle.
    s = sum(math.sin(4 * c[2]) for c in centers)
    c4 = sum(math.cos(4 * c[2]) for c in centers)
    psi = math.atan2(s, c4) / 4
    return BoxEstimate(x, y, psi, maze.cell_of(x, y), len(centers))
