import math
import pathlib

import pytest

from maze_pusher import fill_map, maze
from maze_pusher.geometry import Pose

MAPS = pathlib.Path(__file__).resolve().parents[1] / "maps"
MAP = str(MAPS / "maze")


@pytest.mark.parametrize("name", ["maze", "maze_drawn"])
def test_every_maze_wall_is_in_the_map(name):
    resolution, origin = fill_map.read_yaml(str(MAPS / name))
    rows = fill_map.read_pgm(str(MAPS / name) + ".pgm")
    for a, b in maze.WALLS:
        for row, col in fill_map.wall_pixels(a, b, rows, resolution, origin):
            assert fill_map.wall_near(rows, row, col), f"wall {a}-{b} is missing at pixel {(row, col)}"


def test_the_scan_is_kept():
    scan = fill_map.read_pgm(MAP + "_scan.pgm")
    filled = fill_map.read_pgm(MAP + ".pgm")
    for r, (old, new) in enumerate(zip(scan, filled)):
        for c, (o, n) in enumerate(zip(old, new)):
            assert o == n or n == fill_map.WALL, f"pixel {(r, c)} changed from {o} to {n}"


def test_grid_placed_where_slam_says_the_robot_started(monkeypatch):
    monkeypatch.setattr(maze, "MAP_TO_GRID", maze.MAP_TO_GRID)  # put it back after the test
    start_in_map = Pose(0.03, -0.01, math.radians(2))
    maze.place_grid_at_start(start_in_map)
    start = maze.grid_to_map(Pose(*maze.cell_center(maze.START), 0.0))
    assert math.isclose(start.x, 0.03, abs_tol=1e-9) and math.isclose(start.y, -0.01, abs_tol=1e-9)
    assert math.isclose(start.theta, math.radians(2), abs_tol=1e-9)
    east = maze.map_to_grid(Pose(start.x + math.cos(start.theta) * maze.CELL,
                                 start.y + math.sin(start.theta) * maze.CELL, 0.0))
    assert maze.cell_of(east.x, east.y) == maze.neighbor(maze.START, "E")
