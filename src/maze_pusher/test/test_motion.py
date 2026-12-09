"""The motions, tried in the simulator."""
import math

from maze_pusher import maze, settings
from maze_pusher.geometry import Pose
from maze_pusher.motion import BackUp, Straight, Turn, rear_gap
from maze_pusher.sim.world import DT, MazeSim


def run(sim, motion, seconds=20.0):
    for _ in range(int(seconds / DT)):
        if motion.done:
            break
        sim.cmd_vel(*motion.step(sim.odom(), DT))
        sim.step()
    sim.cmd_vel(0, 0)
    sim.step(0.5)
    return motion.done


def test_turn_in_place_reaches_the_heading():
    sim = MazeSim("empty", seed=0)
    assert run(sim, Turn(math.pi / 2))
    assert abs(math.degrees(sim.odom().theta) - 90) < 2


def test_straight_line_ends_where_asked():
    sim = MazeSim("empty", seed=0)
    sim.place_robot(*maze.cell_center((0, 2)), 0.0)  # west end of the open middle row
    assert run(sim, Straight((0.0, 0.0), (0.8, 0.0), 0.15))
    o = sim.odom()
    assert abs(o.x - 0.8) < 0.015 and abs(o.y) < 0.01


def test_straight_line_steers_out_a_sideways_error():
    sim = MazeSim("empty", seed=0)
    x, y = maze.cell_center((0, 2))
    sim.place_robot(x, y + 0.03, 0.0)  # start 3 cm off the line (odometry doesn't know)
    start = sim.odom()
    assert run(sim, Straight((start.x, start.y - 0.03), (start.x + 0.8, start.y - 0.03), 0.15))
    assert abs(sim.robot.y - y) < 0.01


def test_back_up_keeps_its_heading():
    sim = MazeSim("empty", seed=0)
    x, y = maze.cell_center((2, 2))  # open to the west
    sim.place_robot(x, y, 0.0)
    start = sim.odom()
    assert run(sim, BackUp(Pose(start.x, start.y, start.theta), 0.3))
    assert abs(math.degrees(sim.robot.theta)) < 2
    assert abs(sim.robot.x - (x - 0.3)) < 0.02


def test_back_up_squares_up_with_the_corridor():
    # A push ended 6 degrees off the grid. Backing up holding that crooked heading
    # would drift toward a side wall; given the corridor's heading, it squares up.
    sim = MazeSim("empty", seed=0)
    x, y = maze.cell_center((2, 2))  # open to the west
    sim.place_robot(x, y, math.radians(6))
    start = sim.odom()  # odometry starts at 0, so the corridor's heading is -6 degrees in odom
    assert run(sim, BackUp(Pose(start.x, start.y, start.theta), 0.3, heading=math.radians(-6)))
    assert abs(math.degrees(sim.robot.theta)) < 2
    assert abs(sim.robot.y - y) < 0.01


def test_back_up_stops_before_a_wall_the_lidar_sees():
    sim = MazeSim("empty", seed=0)
    x, y = maze.cell_center(maze.START)  # the start cell has a wall to the west
    sim.place_robot(x + 0.15, y, 0.0)
    sim.step(0.5)  # let a scan come in
    start = sim.odom()
    wall_behind = lambda: rear_gap(sim.lidar_points()) < settings.WALL_STOP
    back_up, hit = BackUp(start, 0.30, wall_behind), False
    for _ in range(int(10 / DT)):
        if back_up.done:
            break
        sim.cmd_vel(*back_up.step(sim.odom(), DT))
        sim.step()
        hit = hit or sim.stuck
    assert back_up.done and not hit
    gap = rear_gap(sim.lidar_points())
    assert 0.06 < gap < settings.WALL_STOP
    assert math.hypot(sim.odom().x - start.x, sim.odom().y - start.y) < 0.25  # stopped well short of 0.30


def test_rear_gap_only_counts_points_the_robot_would_back_into():
    back, half = settings.BODY_BACK, settings.BODY_HALF_WIDTH
    assert rear_gap([]) == math.inf
    assert rear_gap([(0.3, 0.0), (0.0, 0.2), (-0.05, 0.0), (-back - 0.1, half + 0.05)]) == math.inf  # ahead, beside, inside, off to the side
    assert abs(rear_gap([(-back - 0.20, 0.0), (-back - 0.07, half), (-back - 0.30, -0.05)]) - 0.07) < 1e-9
