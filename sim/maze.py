"""The sample maze from the project plan (Section 4), in one place.

Cells are 0.40 m squares. Cell (c, r) is column c (west to east) and row r
(south to north). The map origin is the center of the start cell (0, 0), so
cell (c, r) has its center at (0.4 c, 0.4 r) meters.
"""

CELL = 0.40          # meters
SIZE = 5             # the maze is 5 x 5 cells
START = (0, 0)       # the robot starts here, facing east
TARGET = (2, 4)      # the block has to end up here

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
    "empty": {"block": None, "obstacle": None},
}

# Each box has one tag on each of its four sides.
BLOCK_TAGS = (0, 1, 2, 3)
OBSTACLE_TAGS = (4, 5, 6, 7)


def cell_center(cell):
    """Center of a cell in meters, map frame."""
    c, r = cell
    return CELL * c, CELL * r


def corner_point(corner):
    """A grid corner in meters, map frame."""
    i, j = corner
    return CELL * i - CELL / 2, CELL * j - CELL / 2
