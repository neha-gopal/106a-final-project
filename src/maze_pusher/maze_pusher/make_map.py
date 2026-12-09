"""Draw the maze map straight from maze.py: every wall exactly where the plan puts it.

    ros2 run maze_pusher make_map src/maze_pusher/maps/maze_drawn

writes maze_drawn.pgm and maze_drawn.yaml; use them with map:=maze_drawn. This
map only fits if every panel sits on its tape line. The pixels are 1 inch, so
every wall lands exactly on a pixel edge. The map is placed in the same frame
as the 12/5 scan, so the same MAP_TO_GRID works for both maps. Draw it again
after changing MAP_TO_GRID.
"""
import sys

from maze_pusher import maze

RESOLUTION = 0.0254  # meters per pixel: 1 inch, so a 16 inch cell is exactly 16 pixels
MARGIN = 0.3048      # unknown space drawn around the maze (12 pixels)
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

    # Put the grid where MAP_TO_GRID says it is, so AMCL sees these walls where
    # it sees them on the scan. AMCL reads every pixel half a pixel toward -x
    # and -y from where it really is, so move the origin half a pixel back.
    ox = low + maze.MAP_TO_GRID.x + RESOLUTION / 2
    oy = low + maze.MAP_TO_GRID.y + RESOLUTION / 2
    with open(prefix + ".pgm", "wb") as f:
        f.write(f"P5\n{n} {n}\n255\n".encode())
        for row in reversed(image):  # the image's first row is the top of the map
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
