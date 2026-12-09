"""The maze, in one place.

A 4 x 4 grid of 16 inch (0.4064 m) squares. Cell (c, r) is column c (west to
east) and row r (south to north). The grid frame has its origin at the
center of cell (0, 0), x east and y north, so cell (c, r) has its center at
(CELL c, CELL r). MAP_TO_GRID says where this grid sits on the robot's map.

Drawing (the robot enters through the gap at the bottom; T is the target; in
L5 it leaves through the gap at the top, to X):

          X
    +---+   +---+---+
    |       |       |
    +   +---+   +   +
    |               |
    +---+   +   +---+
    |   |   |       |
    +   +   +---+   +
    |   T   |       |
    +---+---+   +---+
"""
import math

from maze_pusher.geometry import Pose, compose, invert

CELL = 0.4064             # 16 inches
SIZE = 4
START = (2, 0)            # the robot starts in the bottom gap, facing east
TARGET = (1, 0)           # the block has to end up here
EXIT = (1, 4)             # just outside the gap in the top wall: in L5 the robot walks out to here (never a box)

# Walls as straight lines between grid corners. Corner (i, j) is the
# south-west corner of cell (i, j). These match the drawing above.
WALLS = [
    ((0, 0), (2, 0)), ((3, 0), (4, 0)),  # bottom, with the entrance gap above cell (2, 0)
    ((0, 4), (1, 4)), ((2, 4), (4, 4)),  # top, with a gap above cell (1, 3)
    ((0, 0), (0, 4)), ((4, 0), (4, 4)),  # left and right
    ((2, 0), (2, 2)), ((2, 1), (3, 1)),  # around the entrance
    ((1, 1), (1, 2)), ((0, 2), (1, 2)),  # the left side
    ((3, 2), (4, 2)),                    # right side, middle
    ((1, 3), (2, 3)), ((2, 3), (2, 4)),  # top left
]

# Box layouts for the test table. None means no box. The corridors are one
# cell wide, so the only cell the block can be pushed into the target from is
# (1, 1), pushed south by the robot standing at (1, 2). That leaves no room
# for the old L2 (push, walk around, push another way), so it is gone.
#
# "leave": True (only L5) means the robot must also walk out to EXIT after the
# block is on the target. The only way out goes through (0, 2), so L3's boxes
# can't be used for that: L3's obstacle can only be pushed west into (0, 2),
# where it blocks the way out for good. In L5 the obstacle blocks the corridor
# up to the middle row instead and hides the block, so the robot pushes it
# north into (2, 3) first, then looks for the block.
LAYOUTS = {
    "L1": {"block": (1, 1), "obstacle": None},       # one push south
    "L3": {"block": (1, 1), "obstacle": (1, 2)},     # obstacle where the robot must stand: push it west first
    "L4": {"block": (0, 0), "obstacle": None},       # stuck in a corner: unsolvable
    "L5": {"block": (1, 1), "obstacle": (2, 2), "leave": True},  # push the obstacle north, the block south, then leave
    "empty": {"block": None, "obstacle": None},
}

# Where the grid frame sits in the map frame (x, y, angle). With AMCL on the
# saved map, measure it in RViz (plan Section 5): change it until maze.py's
# black lines sit on the LiDAR dots. Don't line them up with the gray map
# image, which looks half a pixel off: AMCL reads every map pixel half a pixel
# toward -x and -y. On the 12/5 scan that is (-0.72, 0.01), lined up with the
# image by eye, minus half a 5 cm pixel. make_map draws its map in this frame
# too. Only with SLAM instead of AMCL, the mission replaces it at the start of
# every run (place_grid_at_start below).
MAP_TO_GRID = Pose(-0.745, -0.015, 0.0)

DIRECTIONS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
HEADINGS = {"E": 0.0, "N": math.pi / 2, "W": math.pi, "S": -math.pi / 2}


def cell_center(cell):
    """Center of a cell in meters, grid frame."""
    c, r = cell
    return CELL * c, CELL * r


def cell_of(x, y):
    """The cell a point (grid frame) lies in."""
    return round(x / CELL), round(y / CELL)


def corner_point(corner):
    """A grid corner in meters, grid frame."""
    i, j = corner
    return CELL * i - CELL / 2, CELL * j - CELL / 2


def neighbor(cell, direction):
    dc, dr = DIRECTIONS[direction]
    return cell[0] + dc, cell[1] + dr


def _wall_edges():
    """Every pair of side-by-side cells with a wall between them."""
    edges = set()
    for (i0, j0), (i1, j1) in WALLS:
        if j0 == j1:  # horizontal wall along y = j0
            for i in range(min(i0, i1), max(i0, i1)):
                edges.add(frozenset({(i, j0 - 1), (i, j0)}))
        else:         # vertical wall along x = i0
            for j in range(min(j0, j1), max(j0, j1)):
                edges.add(frozenset({(i0 - 1, j), (i0, j)}))
    return edges


WALL_EDGES = _wall_edges()


def _wall_points(step=0.01):
    """Points every step meters along every wall, grid frame."""
    points = []
    for a, b in WALLS:
        (xa, ya), (xb, yb) = corner_point(a), corner_point(b)
        n = round(math.hypot(xb - xa, yb - ya) / step)
        points += [(xa + (xb - xa) * k / n, ya + (yb - ya) * k / n) for k in range(n + 1)]
    return points


WALL_POINTS = _wall_points()  # the walls as dots, so the back-up check can treat them like LiDAR points


def inside(cell):
    return 0 <= cell[0] < SIZE and 0 <= cell[1] < SIZE


def blocked(cell, direction):
    """True if a wall (or the edge of the maze) stops a move from cell in direction."""
    nxt = neighbor(cell, direction)
    return not inside(nxt) or frozenset({cell, nxt}) in WALL_EDGES


def map_to_grid(pose):
    """Convert a pose from the map frame to the grid frame."""
    return compose(invert(MAP_TO_GRID), pose)


def grid_to_map(pose):
    """Convert a pose from the grid frame to the map frame."""
    return compose(MAP_TO_GRID, pose)


def place_grid_at_start(start_in_map):
    """Line the grid up with a map that SLAM started building where the robot stood.

    SLAM's map starts wherever the robot is, not on our grid. The robot always
    starts on the START cross facing east, so the pose SLAM reports there is the
    START cell's center: MAP_TO_GRID is that pose with the step from the grid
    origin to START taken back off.
    """
    global MAP_TO_GRID
    MAP_TO_GRID = compose(start_in_map, invert(Pose(*cell_center(START), 0.0)))
