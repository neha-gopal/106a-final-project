"""Maze layout: a 4 x 4 grid of 16 in (0.4064 m) cells.

Cell (c, r) is column c (west to east), row r (south to north). The grid frame
has its origin at the center of cell (0, 0), x east, y north.

Robot enters at the bottom gap, T is the target, and in L5 it leaves at X:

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
START = (2, 0)            # bottom gap, facing east
TARGET = (1, 0)
EXIT = (1, 4)             # just outside the top gap (L5 only)

# walls between grid corners; corner (i, j) is the SW corner of cell (i, j)
WALLS = [
    ((0, 0), (2, 0)), ((3, 0), (4, 0)),  # bottom, with the entrance gap below cell (2, 0)
    ((0, 4), (1, 4)), ((2, 4), (4, 4)),  # top, with a gap above cell (1, 3)
    ((0, 0), (0, 4)), ((4, 0), (4, 4)),  # left and right
    ((2, 0), (2, 2)), ((2, 1), (3, 1)),  # around the entrance
    ((1, 1), (1, 2)), ((0, 2), (1, 2)),  # left side
    ((3, 2), (4, 2)),                    # right side, middle
    ((1, 3), (2, 3)), ((2, 3), (2, 4)),  # top left
]

# Box layouts for the tests. "leave" means the robot also walks out to EXIT.
# No L2: corridors are one cell wide, so there's no room to push, walk around,
# and push a second way.
LAYOUTS = {
    "L1": {"block": (1, 1), "obstacle": None},       # one push south
    "L3": {"block": (1, 1), "obstacle": (1, 2)},     # obstacle is where the robot must stand, push it west first
    "L4": {"block": (0, 0), "obstacle": None},       # corner, unsolvable
    "L5": {"block": (1, 1), "obstacle": (2, 2), "leave": True},  # obstacle north, block south, then leave
    "empty": {"block": None, "obstacle": None},
}

# Grid frame pose in the map frame (x, y, theta) for the 12/5 map. Lined up by
# eye at (-0.72, 0.01), then shifted half a 5 cm pixel toward -x, -y since AMCL
# reads map pixels offset that way. With SLAM, place_grid_at_start() replaces it.
MAP_TO_GRID = Pose(-0.745, -0.015, 0.0)

DIRECTIONS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
HEADINGS = {"E": 0.0, "N": math.pi / 2, "W": math.pi, "S": -math.pi / 2}


def cell_center(cell):
    """Cell center in meters, grid frame."""
    c, r = cell
    return CELL * c, CELL * r


def cell_of(x, y):
    """Cell containing a grid-frame point."""
    return round(x / CELL), round(y / CELL)


def corner_point(corner):
    """Grid corner in meters, grid frame."""
    i, j = corner
    return CELL * i - CELL / 2, CELL * j - CELL / 2


def neighbor(cell, direction):
    dc, dr = DIRECTIONS[direction]
    return cell[0] + dc, cell[1] + dr


def _wall_edges():
    """Pairs of adjacent cells with a wall between them."""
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
    """Points every step meters along each wall, grid frame."""
    points = []
    for a, b in WALLS:
        (xa, ya), (xb, yb) = corner_point(a), corner_point(b)
        n = round(math.hypot(xb - xa, yb - ya) / step)
        points += [(xa + (xb - xa) * k / n, ya + (yb - ya) * k / n) for k in range(n + 1)]
    return points


WALL_POINTS = _wall_points()  # so the back-up check can treat walls like LiDAR points


def inside(cell):
    return 0 <= cell[0] < SIZE and 0 <= cell[1] < SIZE


def blocked(cell, direction):
    """True if a wall or the maze edge blocks a move from cell in direction."""
    nxt = neighbor(cell, direction)
    return not inside(nxt) or frozenset({cell, nxt}) in WALL_EDGES


def map_to_grid(pose):
    return compose(invert(MAP_TO_GRID), pose)


def grid_to_map(pose):
    return compose(MAP_TO_GRID, pose)


def place_grid_at_start(start_in_map):
    """Set MAP_TO_GRID for SLAM from the robot's map pose on the START cross (facing east)."""
    global MAP_TO_GRID
    MAP_TO_GRID = compose(start_in_map, invert(Pose(*cell_center(START), 0.0)))
