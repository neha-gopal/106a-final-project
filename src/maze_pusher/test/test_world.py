"""Checks that the simulator behaves like the real world in the ways we rely on."""
import math

from maze_pusher import maze, settings
from maze_pusher.sim.world import MazeSim

NORTH, SOUTH = math.pi / 2, -math.pi / 2
HALF = settings.BOX_SIZE / 2
COLUMN = maze.cell_center((2, 1)), maze.cell_center((2, 2))  # open north-south run for pushing


def drive(sim, v, w, seconds):
    sim.cmd_vel(v, w)
    sim.step(seconds)
    sim.cmd_vel(0, 0)
    sim.step(0.5)


def test_walls_stop_the_robot_but_odometry_keeps_counting():
    sim = MazeSim("empty")
    west_wall = maze.cell_center(maze.START)[0] - maze.CELL / 2
    drive(sim, -0.1, 0, 3.0)  # back straight into the west wall
    assert sim.robot.x > west_wall + 0.098 - 0.01
    assert sim.odom().x < -0.25


def test_centered_push_moves_the_box_straight():
    sim = MazeSim("L1")
    (x, _), (bx, by) = COLUMN
    sim.place_box("block", bx, by)
    sim.place_robot(x, by - 0.30, NORTH)
    drive(sim, 0.08, 0, 5.0)
    block = sim.boxes["block"]
    assert block.y > by + 0.1
    assert abs(block.x - bx) < 0.01
    assert abs(math.degrees(block.psi)) < 5


def test_a_flat_push_squares_up_a_tilted_box():
    sim = MazeSim("L1")
    (x, _), (bx, by) = COLUMN
    sim.place_box("block", bx, by, math.radians(20))
    sim.place_robot(x, by - 0.45, NORTH)
    drive(sim, 0.08, 0, 6.0)
    assert abs(math.degrees(sim.boxes["block"].psi)) < 5


def test_pushing_past_the_middle_of_a_face_spins_the_box():
    sim = MazeSim("L1")
    (x, _), (bx, by) = COLUMN
    sim.place_box("block", bx, by)
    sim.place_robot(x + 0.10, by - 0.45, NORTH)  # robot front no longer covers the face's middle
    drive(sim, 0.08, 0, 7.0)
    assert abs(math.degrees(sim.boxes["block"].psi)) > 5


def test_a_box_cannot_be_pushed_through_a_wall():
    sim = MazeSim("L4")  # block in cell (0, 0), against the south wall
    x, y = maze.cell_center((0, 1))
    sim.place_robot(x, y, SOUTH)
    sim.cmd_vel(0.08, 0)
    sim.step(8.0)
    south_side = sim.boxes["block"].y - HALF
    assert sim.stuck
    # The camera mount sticks out past a 2 in box, so it hits the wall a few cm first.
    assert -maze.CELL / 2 < south_side < -maze.CELL / 2 + 0.05


def test_tags_are_seen_from_a_distance_but_not_up_close():
    sim = MazeSim("L1")  # block in cell (1, 1)
    x, y = maze.cell_center((1, 2))
    by = maze.cell_center((1, 1))[1]
    sim.place_robot(x, y, SOUTH)
    sim.step(1.0)
    assert {d.id for d in sim.tag_detections()} == {settings.BLOCK_TAG}
    sim.place_robot(x, by + HALF + settings.BODY_FRONT, SOUTH)  # robot front touching the block
    sim.tag_detections()
    sim.step(1.0)
    assert sim.tag_detections() == []


def test_tags_blur_while_turning_fast():
    sim = MazeSim("L1")
    x, y = maze.cell_center((1, 2))
    sim.place_robot(x, y, SOUTH)
    sim.cmd_vel(0, 2.0)
    sim.step(0.5)  # let it speed up
    sim.tag_detections()
    sim.step(1.0)
    assert sim.tag_detections() == []
