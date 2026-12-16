"""2D geometry helpers used by the robot code and the simulator."""
import math
from collections import namedtuple

import numpy as np

Pose = namedtuple("Pose", "x y theta")  # m, m, rad


def wrap(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """Pose b (given relative to a) expressed in a's parent frame."""
    c, s = math.cos(a.theta), math.sin(a.theta)
    return Pose(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.theta + b.theta))


def invert(a):
    """Inverse pose, so compose(a, invert(a)) is (0, 0, 0)."""
    c, s = math.cos(a.theta), math.sin(a.theta)
    return Pose(-c * a.x - s * a.y, s * a.x - c * a.y, wrap(-a.theta))


def wrap90(angle):
    """Wrap an angle to [-pi/4, pi/4), for square boxes."""
    return (angle + math.pi / 4) % (math.pi / 2) - math.pi / 4


def rectangle(xmin, xmax, ymin, ymax):
    """Corners of a rectangle, counterclockwise."""
    return np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]], dtype=float)


def transform(points, x, y, theta):
    """Move points from a body frame at (x, y, theta) into the map frame."""
    c, s = math.cos(theta), math.sin(theta)
    return points @ np.array([[c, s], [-s, c]]) + np.array([x, y])


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _edge_normals(poly):
    edges = np.roll(poly, -1, axis=0) - poly
    normals = np.stack([-edges[:, 1], edges[:, 0]], axis=1)
    return normals / np.linalg.norm(normals, axis=1, keepdims=True)


def overlap(a, b):
    """Separating axis test for two convex polygons.

    Returns None if they don't touch, else the shortest vector that pushes b out of a.
    """
    best = None
    for axis in np.vstack([_edge_normals(a), _edge_normals(b)]):
        pa, pb = a @ axis, b @ axis
        forward = pa.max() - pb.min()   # push b along +axis
        backward = pb.max() - pa.min()  # or along -axis
        if forward <= 0 or backward <= 0:
            return None
        move = axis * forward if forward < backward else -axis * backward
        if best is None or np.hypot(*move) < np.hypot(*best):
            best = move
    return best


def inside(point, poly):
    """True if point is inside a counterclockwise convex polygon."""
    edges = np.roll(poly, -1, axis=0) - poly
    to_point = point - poly
    return bool(np.all(edges[:, 0] * to_point[:, 1] - edges[:, 1] * to_point[:, 0] >= 0))


def contact_point(a, b, fallback):
    """Rough middle of where polygons a and b touch."""
    points = [p for p in a if inside(p, b)] + [p for p in b if inside(p, a)]
    return np.mean(points, axis=0) if points else fallback


def segments_cross(p1, p2, q1, q2):
    d1, d2 = cross(q2 - q1, p1 - q1), cross(q2 - q1, p2 - q1)
    d3, d4 = cross(p2 - p1, q1 - p1), cross(p2 - p1, q2 - p1)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0)


def segment_hits_polygon(p, q, poly):
    """True if segment pq crosses an edge of poly."""
    return any(segments_cross(p, q, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
