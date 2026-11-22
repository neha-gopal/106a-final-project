"""Draw the maze map straight from maze.py, as a backup for the Cartographer map.

    ros2 run maze_pusher make_map src/maze_pusher/maps/maze

writes maze.pgm and maze.yaml. Its origin is exactly the center of the start
cell, so it lines up with the grid by construction (MAP_TO_GRID stays zero).
It only works if the real maze is built to the plan's measurements.
"""
import sys

from maze_pusher import maze

RESOLUTION = 0.025   # meters per pixel
MARGIN = 0.3         # unknown space drawn around the maze
WALL_PIXELS = 2


def draw(prefix):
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

    with open(prefix + ".pgm", "wb") as f:
        f.write(f"P5\n{n} {n}\n255\n".encode())
        for row in reversed(image):  # the image's first row is the top of the map
            f.write(bytes(row))
    name = prefix.rsplit("/", 1)[-1]
    with open(prefix + ".yaml", "w") as f:
        f.write(f"image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
                f"origin: [{low:.3f}, {low:.3f}, 0.0]\nnegate: 0\n"
                f"occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    print(f"wrote {prefix}.pgm and {prefix}.yaml ({n} x {n} pixels)")


def main():
    draw(sys.argv[1] if len(sys.argv) > 1 else "maze")


if __name__ == "__main__":
    main()
