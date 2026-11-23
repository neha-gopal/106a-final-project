"""The sample maze from the project plan (Section 4), in one place.

Cells are 0.40 m squares. Cell (c, r) is column c (west to east) and row r
(south to north). The grid frame has its origin at the center of the start
cell (0, 0), x east and y north, so cell (c, r) has its center at
(0.4 c, 0.4 r). The map from Session 1 should line up with this; if it is
off, measure the offset in RViz and put it in MAP_TO_GRID.
"""
import math

from maze_pusher.geometry import Pose, compose, invert

CELL = 0.40
SIZE = 5
START = (0, 0)            # the robot starts here, facing east
TARGET = (2, 4)           # the block has to end up here

# Walls as straight lines between grid corners. Corner (i, j) is the
# south-west corner of cell (i, j). These match the drawing in the plan.
WALLS = [
    ((0, 0), (5, 0)), ((5, 0), (5, 5)), ((5, 5), (0, 5)), ((0, 5), (0, 0)),  # outside
    ((0, 2), (2, 2)), ((3, 2), (5, 2)),  # between the bottom room and the top room
    ((2, 2), (2, 3)), ((3, 2), (3, 3)),  # the two sides of the corridor
    ((4, 4), (4, 5)),                    # short optional wall, top right
]

# Box layouts from the plan's test table (Section 9). None means no box.
LAYOUTS = {
    "L1": {"block": (2, 2), "obstacle": None},
    "L2": {"block": (1, 1), "obstacle": None},
    "L3": {"block": (1, 1), "obstacle": (2, 0)},
    "L4": {"block": (2, 0), "obstacle": None},
    # Stretch tier (plan Section 10): the obstacle sits just below the target,
    # so the robot must push it up into the target cell and then off to the side.
    "L5": {"block": (1, 1), "obstacle": (2, 3)},
    "empty": {"block": None, "obstacle": None},
}

# Where the grid frame sits in the map frame (x, y, angle). Measure it in RViz
# after making the map (plan Section 5). Zero means the map and grid match,
# which is true for the drawn map from make_map. A Cartographer map starts at
# the robot's IMU, 3.2 cm behind base_link, so expect about (0.032, 0, 0) there.
MAP_TO_GRID = Pose(0.0, 0.0, 0.0)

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
