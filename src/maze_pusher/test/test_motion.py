"""The motions, tried in the simulator."""
import math

from maze_pusher import maze
from maze_pusher.geometry import Pose
from maze_pusher.motion import BackUp, Straight, Turn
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
