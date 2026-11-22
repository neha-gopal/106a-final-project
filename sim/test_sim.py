"""Checks that the simulator behaves like the real world in the ways we rely on.

    python3 sim/test_sim.py          # no extra installs needed
    python3 -m pytest sim            # also works if you have pytest
"""
import contextlib
import io
import math

import example_run
import maze
from world import MazeSim

NORTH, SOUTH = math.pi / 2, -math.pi / 2


def drive(sim, v, w, seconds):
    sim.cmd_vel(v, w)
    sim.step(seconds)
    sim.cmd_vel(0, 0)
    sim.step(0.5)


def test_walls_stop_the_robot_but_odometry_keeps_counting():
    sim = MazeSim("empty")
    drive(sim, -0.1, 0, 3.0)  # back straight into the west wall
    assert sim.robot.x > -0.2 + 0.098 - 0.01
    assert sim.odom().x < -0.25


def test_centered_push_moves_the_box_straight():
    sim = MazeSim("L1")
    x, y = maze.cell_center((2, 1))
    sim.place_robot(x, y, NORTH)
    drive(sim, 0.08, 0, 5.0)
    block = sim.boxes["block"]
    assert block.y > 0.8 + 0.1
    assert abs(block.x - 0.8) < 0.01
    assert abs(math.degrees(block.psi)) < 5


def test_a_flat_push_squares_up_a_tilted_box():
    sim = MazeSim("L1")
    sim.place_box("block", 0.4, 1.2, math.radians(20))
    sim.place_robot(0.4, 0.75, NORTH)
    drive(sim, 0.08, 0, 6.0)
    assert abs(math.degrees(sim.boxes["block"].psi)) < 5


def test_pushing_past_the_middle_of_a_face_spins_the_box():
    sim = MazeSim("L1")
    sim.place_box("block", 0.4, 1.2)
    sim.place_robot(0.4 + 0.10, 0.75, NORTH)  # robot front no longer covers the face's middle
    drive(sim, 0.08, 0, 7.0)
    assert abs(math.degrees(sim.boxes["block"].psi)) > 5


def test_a_box_cannot_be_pushed_through_a_wall():
    sim = MazeSim("L4")
    x, y = maze.cell_center((2, 1))
    sim.place_robot(x, y, SOUTH)
    sim.cmd_vel(0.08, 0)
    sim.step(8.0)
    south_side = sim.boxes["block"].y - 0.1
    assert sim.stuck
    assert -0.2 < south_side < -0.18


def test_tags_are_seen_from_a_distance_but_not_up_close():
    sim = MazeSim("L1")
    x, y = maze.cell_center((2, 0))
    sim.place_robot(x, y, NORTH)
    sim.step(1.0)
    assert {d.id for d in sim.tag_detections()} == {3}  # the block's south side
    sim.place_robot(x, 0.8 - 0.1 - 0.04, NORTH)  # robot front touching the block
    sim.tag_detections()
    sim.step(1.0)
    assert sim.tag_detections() == []


def test_tags_blur_while_turning_fast():
    sim = MazeSim("L1")
    x, y = maze.cell_center((2, 0))
    sim.place_robot(x, y, NORTH)
    sim.cmd_vel(0, 2.0)
    sim.step(0.5)  # let it speed up
    sim.tag_detections()
    sim.step(1.0)
    assert sim.tag_detections() == []


def test_example_run_gets_the_block_to_the_target():
    sim = MazeSim("L1", seed=0)
    with contextlib.redirect_stdout(io.StringIO()):
        example_run.push_block_L1(example_run.Run(sim))
    assert sim.block_error() < 0.05


if __name__ == "__main__":
    tests = [f for name, f in sorted(globals().items()) if name.startswith("test_")]
    for test in tests:
        test()
        print("ok  ", test.__name__)
    print(f"all {len(tests)} tests passed")
