"""Draw maze.py's walls into a scanned map wherever the scan missed them.

    ros2 run maze_pusher fill_map src/maze_pusher/maps/maze

Run it after saving a Cartographer map and setting MAP_TO_GRID, then rebuild.
AMCL can only match a lidar hit against a wall that is in its map, so a wall
the scan never saw makes localization worse right next to it. Everything the
scan saw is kept. A wall pixel is added only where maze.py has a wall and the
scan has none within NEAR pixels, so a scanned wall that sits a little off
maze.py's line is left alone. The untouched scan is saved once as
<prefix>_scan.pgm, and every run starts from that copy.
"""
import math
import os
import shutil
import sys

from maze_pusher import maze

WALL = 0
NEAR = 2   # pixels; at 5 cm per pixel, a scanned wall within 10 cm counts as the same wall


def read_yaml(prefix):
    """The map's resolution and origin (x, y)."""
    info = {}
    with open(prefix + ".yaml") as f:
        for line in f:
            if ":" in line:
                key, value = line.split(":", 1)
                info[key.strip()] = value.strip()
    resolution = float(info["resolution"])
    origin = [float(v) for v in info["origin"].strip("[]").split(",")[:2]]
    return resolution, origin


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    fields, i = [], 0
    while len(fields) < 4:  # P5, width, height, max value; skip comments
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i)
            continue
        start = i
        while not data[i:i + 1].isspace():
            i += 1
        fields.append(data[start:i])
    width, height = int(fields[1]), int(fields[2])
    pixels = data[i + 1:i + 1 + width * height]
    return [bytearray(pixels[r * width:(r + 1) * width]) for r in range(height)]


def write_pgm(path, rows):
    with open(path, "wb") as f:
        f.write(f"P5\n{len(rows[0])} {len(rows)}\n255\n".encode())
        for row in rows:
            f.write(bytes(row))


def pixel(x, y, rows, resolution, origin):
    """(row, column) of the pixel AMCL reads at a map-frame point; row 0 is the top of the image.

    AMCL rounds to the nearest pixel where it should round down, so it reads
    every pixel half a pixel off, and MAP_TO_GRID allows for that (see maze.py).
    """
    col = math.floor((x - origin[0]) / resolution + 0.5)
    row = len(rows) - 1 - math.floor((y - origin[1]) / resolution + 0.5)
    return row, col


def wall_near(rows, row, col):
    return any(rows[r][c] == WALL
               for r in range(max(row - NEAR, 0), min(row + NEAR + 1, len(rows)))
               for c in range(max(col - NEAR, 0), min(col + NEAR + 1, len(rows[0]))))


def wall_pixels(a, b, rows, resolution, origin):
    """Every map pixel along one maze.py wall, from corner a to corner b."""
    (x0, y0), (x1, y1) = maze.corner_point(a), maze.corner_point(b)
    steps = math.ceil(math.hypot(x1 - x0, y1 - y0) / (resolution / 2))
    found = []
    for k in range(steps + 1):
        t = k / steps
        p = maze.grid_to_map(maze.Pose(x0 + t * (x1 - x0), y0 + t * (y1 - y0), 0.0))
        rc = pixel(p.x, p.y, rows, resolution, origin)
        if rc not in found:
            found.append(rc)
    return found


def fill(prefix):
    scan_copy = prefix + "_scan.pgm"
    if not os.path.exists(scan_copy):
        shutil.copy(prefix + ".pgm", scan_copy)
    resolution, origin = read_yaml(prefix)
    scan = read_pgm(scan_copy)
    filled = [bytearray(row) for row in scan]
    for a, b in maze.WALLS:
        added = 0
        for row, col in wall_pixels(a, b, scan, resolution, origin):
            if not wall_near(scan, row, col):
                filled[row][col] = WALL
                added += 1
        if added:
            print(f"wall {a}-{b}: added {added} pixels")
    write_pgm(prefix + ".pgm", filled)
    print(f"wrote {prefix}.pgm (the scan alone is in {scan_copy})")


def main():
    fill(sys.argv[1] if len(sys.argv) > 1 else "maze")


if __name__ == "__main__":
    main()
