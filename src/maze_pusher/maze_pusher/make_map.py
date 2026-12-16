"""Draw a map straight from the walls in maze.py (use with map:=maze_drawn).

    ros2 run maze_pusher make_map src/maze_pusher/maps/maze_drawn

Only matches the real maze if every panel is on its tape line. Uses the same
frame as the 12/5 scan, so redraw it after changing MAP_TO_GRID.
"""
import sys

from maze_pusher import maze

RESOLUTION = 0.0254  # 1 in/px, so walls land on pixel edges (16 in cells)
MARGIN = 0.3048      # 12 px of unknown around the maze
WALL_PIXELS = 2


def draw(prefix):
    if maze.MAP_TO_GRID.theta != 0.0:
        sys.exit("make_map can't turn the map: it needs MAP_TO_GRID's angle to be 0")
    low = -maze.CELL / 2 - MARGIN
    size = maze.CELL * maze.SIZE + 2 * MARGIN
    n = round(size / RESOLUTION)
    unknown, free, wall = 205, 254, 0
    image = [[unknown] * n for _ in range(n)]

    def pixel(x, y):
        return round((x - low) / RESOLUTION), round((y - low) / RESOLUTION)

    (x0, y0), (x1, y1) = maze.corner_point((0, 0)), maze.corner_point((maze.SIZE, maze.SIZE))
    (c0, r0), (c1, r1) = pixel(x0, y0), pixel(x1, y1)
    for r in range(r0, r1):
        for c in range(c0, c1):
            image[r][c] = free
    for a, b in maze.WALLS:
        (ca, ra), (cb, rb) = pixel(*maze.corner_point(a)), pixel(*maze.corner_point(b))
        for r in range(min(ra, rb) - 1, max(ra, rb) + WALL_PIXELS - 1):
            for c in range(min(ca, cb) - 1, max(ca, cb) + WALL_PIXELS - 1):
                if 0 <= r < n and 0 <= c < n:
                    image[r][c] = wall

    # offset by MAP_TO_GRID to line up with the scan, plus half a pixel since
    # AMCL reads each pixel half a pixel toward -x/-y
    ox = low + maze.MAP_TO_GRID.x + RESOLUTION / 2
    oy = low + maze.MAP_TO_GRID.y + RESOLUTION / 2
    with open(prefix + ".pgm", "wb") as f:
        f.write(f"P5\n{n} {n}\n255\n".encode())
        for row in reversed(image):  # pgm starts at the top row
            f.write(bytes(row))
    name = prefix.rsplit("/", 1)[-1]
    with open(prefix + ".yaml", "w") as f:
        f.write(f"image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
                f"origin: [{ox:.4f}, {oy:.4f}, 0.0]\nnegate: 0\n"
                f"occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    print(f"wrote {prefix}.pgm and {prefix}.yaml ({n} x {n} pixels)")


def main():
    draw(sys.argv[1] if len(sys.argv) > 1 else "maze_drawn")


if __name__ == "__main__":
    main()
