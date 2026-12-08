import pathlib

from maze_pusher import fill_map, maze

MAP = str(pathlib.Path(__file__).resolve().parents[1] / "maps" / "maze")


def test_every_maze_wall_is_in_the_map():
    resolution, origin = fill_map.read_yaml(MAP)
    rows = fill_map.read_pgm(MAP + ".pgm")
    for a, b in maze.WALLS:
        for row, col in fill_map.wall_pixels(a, b, rows, resolution, origin):
            assert fill_map.wall_near(rows, row, col), f"wall {a}-{b} is missing at pixel {(row, col)}"


def test_the_scan_is_kept():
    scan = fill_map.read_pgm(MAP + "_scan.pgm")
    filled = fill_map.read_pgm(MAP + ".pgm")
    for r, (old, new) in enumerate(zip(scan, filled)):
        for c, (o, n) in enumerate(zip(old, new)):
            assert o == n or n == fill_map.WALL, f"pixel {(r, c)} changed from {o} to {n}"
