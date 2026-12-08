import math
import random

from maze_pusher import maze, settings
from maze_pusher.box_estimator import TagDetection, estimate
from maze_pusher.geometry import Pose

HALF = settings.BOX_SIZE / 2


def tag_on_side(box_x, box_y, psi, side, tag_id=1, stamp=0.0, noise=0.0, rng=random):
    """A detection of the tag on one side of a box (side 0..3). Box in the grid frame, detection in the map frame."""
    a = psi + side * math.pi / 2
    tag = maze.grid_to_map(Pose(box_x + HALF * math.cos(a) + rng.gauss(0, noise),
                                box_y + HALF * math.sin(a) + rng.gauss(0, noise),
                                a + rng.gauss(0, 3 * noise)))
    return TagDetection(tag_id, tag.x, tag.y, tag.theta, stamp)


def test_any_side_gives_the_same_center():
    for side in range(4):
        e = estimate([tag_on_side(0.8, 0.8, 0.0, side)], tag_id=1)
        assert abs(e.x - 0.8) < 1e-9 and abs(e.y - 0.8) < 1e-9
        assert e.cell == (2, 2)


def test_rotation_is_folded_into_plus_minus_45_degrees():
    e = estimate([tag_on_side(0.4, 0.4, math.radians(10), 2)], tag_id=1)
    assert abs(math.degrees(e.psi) - 10) < 1e-6


def test_averaging_beats_noise():
    rng = random.Random(1)
    seen = [tag_on_side(1.2, 0.4, 0.05, 3, noise=0.01, rng=rng) for _ in range(10)]
    e = estimate(seen, tag_id=1)
    assert math.hypot(e.x - 1.2, e.y - 0.4) < 0.01
    assert e.count == 10


def test_old_and_other_detections_are_ignored():
    old = tag_on_side(0.0, 0.0, 0.0, 0, stamp=1.0)
    other = tag_on_side(1.6, 1.6, 0.0, 0, tag_id=5, stamp=5.0)
    new = tag_on_side(0.8, 0.4, 0.0, 0, stamp=5.0)
    e = estimate([old, other, new], tag_id=1, since=2.0)
    assert e.cell == (2, 1)
    assert estimate([old], tag_id=1, since=2.0) is None
    assert estimate([new], tag_id=1, min_count=5) is None
