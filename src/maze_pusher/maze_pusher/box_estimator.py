"""Turn tag detections into a box center, rotation, and cell.

Detections are in the map frame. yaw is the tag's z axis (out of the box face)
projected onto the floor, so the box center is half a box behind the tag.
"""
import math
import statistics
from collections import namedtuple

from maze_pusher import maze, settings
from maze_pusher.geometry import Pose, wrap90

TagDetection = namedtuple("TagDetection", "id x y yaw stamp")
BoxEstimate = namedtuple("BoxEstimate", "x y psi cell count")  # grid frame


def box_center(detection):
    """Box center and rotation from one detection, grid frame."""
    tag = maze.map_to_grid(Pose(detection.x, detection.y, detection.yaw))
    half = settings.BOX_SIZE / 2
    return tag.x - half * math.cos(tag.theta), tag.y - half * math.sin(tag.theta), wrap90(tag.theta)


def estimate(detections, tag_id, since=-math.inf, min_count=1):
    """Combine detections of tag_id with stamp >= since (median position). None if too few."""
    centers = [box_center(d) for d in detections if d.id == tag_id and d.stamp >= since]
    if len(centers) < min_count or not centers:
        return None
    x = statistics.median(c[0] for c in centers)
    y = statistics.median(c[1] for c in centers)
    # square box repeats every 90 deg, so average 4 * psi as an angle
    s = sum(math.sin(4 * c[2]) for c in centers)
    c4 = sum(math.cos(4 * c[2]) for c in centers)
    psi = math.atan2(s, c4) / 4
    return BoxEstimate(x, y, psi, maze.cell_of(x, y), len(centers))
