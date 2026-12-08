"""Whole runs of our mission in the simulator: the plan's test table (Section 9)."""
import pytest

from maze_pusher import maze
from maze_pusher.sim.runner import run


def check_done(layout, pushes):
    sim, mission = run(layout, seed=0)
    assert mission.result == "DONE", mission.events[-1]
    assert mission.pushes == pushes
    assert sim.block_error() < 0.05  # the ruler check
    assert not any("took too long" in text for _, text in mission.events)  # no stalled moves
    assert not any("stopped backing up" in text for _, text in mission.events)  # never backed toward a wall


def test_L1():
    check_done("L1", pushes=1)


def test_L3_moves_the_obstacle_first():
    check_done("L3", pushes=2)


@pytest.mark.parametrize("gap", [0.25, 0.03])
def test_mission_back_up_stops_at_a_wall(gap):
    # The mission's own back-up (as after a push or a timeout) stops for a wall
    # behind: seen by the LiDAR from 25 cm, or from the maze layout at 3 cm,
    # where the LiDAR can't see it.
    from maze_pusher import settings
    from maze_pusher.motion import rear_gap
    from maze_pusher.sim import runner
    sim, mission = runner.make("empty", seed=0)
    x, y = maze.cell_center(maze.START)  # wall to the west
    wall = x - maze.CELL / 2 + 0.005  # west wall's east face
    sim.place_robot(wall + settings.BODY_BACK + gap, y, 0.0)
    sim.step(0.5)
    mission._queue_back_up(0.30)
    hit, next_control = False, sim.time
    while sim.time < 8.0 and mission.state == "LOCALIZE":  # it moves on once the back-up ends
        if sim.time >= next_control:
            next_control += runner.CONTROL_PERIOD
            sim.cmd_vel(*mission.update(sim.time, sim.odom(), sim.amcl_pose(), sim.tag_detections(),
                                        rear_gap(sim.lidar_points())))
        sim.step()
        hit = hit or sim.stuck
    assert not hit
    assert any("stopped backing up" in text for _, text in mission.events)
    assert sim.robot.x - settings.BODY_BACK - wall < settings.WALL_STOP + 0.03  # AMCL's pose is a little off


def test_L4_says_unsolvable_without_pushing():
    sim, mission = run("L4", seed=0)
    assert mission.result == "UNSOLVABLE"
    assert mission.pushes == 0
    assert (sim.boxes["block"].x, sim.boxes["block"].y) == maze.cell_center((0, 0))


def test_block_already_in_target_but_off_center_finishes():
    # A block in the target cell but 7 cm off center: no push can help, so the
    # mission must finish (and say to check with the ruler), not crash.
    from maze_pusher.box_estimator import BoxEstimate
    from maze_pusher.mission import Mission
    mission = Mission()
    x, y = maze.cell_center(maze.TARGET)
    mission.estimates["block"] = BoxEstimate(x + 0.07, y, 0.0, maze.TARGET, 10)
    mission._plan_next()
    assert mission.result == "DONE"
    assert "ruler" in mission.events[-1][1]


def test_never_shoves_a_box_it_cannot_see():
    # Along the middle row the obstacle at (1, 2) hides the block at (0, 2), and
    # no other cell the robot can reach sees past it. The robot must never walk
    # blind into an unseen cell, so it gives up without touching either box.
    maze.LAYOUTS["hidden"] = {"block": (0, 2), "obstacle": (1, 2)}
    try:
        sim, mission = run("hidden", seed=4)
    finally:
        del maze.LAYOUTS["hidden"]
    assert mission.result == "FAILED", mission.events[-1]
    assert mission.pushes == 0
    for name, cell in (("block", (0, 2)), ("obstacle", (1, 2))):
        box = sim.boxes[name]
        assert (box.x, box.y) == maze.cell_center(cell)  # never touched


def test_off_center_block_is_steered_back():
    # A block 5 cm off its tape cross: the push aims back toward the target
    # center (tilted at most MAX_PUSH_TILT_DEG), so it still passes the ruler check.
    import math
    from maze_pusher.motion import rear_gap
    from maze_pusher.sim import runner
    sim, mission = runner.make("L1", seed=0)
    block = sim.boxes["block"]
    sim.place_box("block", block.x + 0.05, block.y)
    next_control = 0.0
    while sim.time < 600 and not mission.result:
        if sim.time >= next_control:
            next_control += runner.CONTROL_PERIOD
            sim.cmd_vel(*mission.update(sim.time, sim.odom(), sim.amcl_pose(), sim.tag_detections(),
                                        rear_gap(sim.lidar_points())))
        sim.step()
    assert mission.result == "DONE", mission.events[-1]
    assert sim.block_error() < 0.05
    assert abs(math.degrees(sim.boxes["block"].psi)) < 15


def test_never_walks_into_a_cell_where_a_tag_was_seen():
    # A block at the edge of the picture reads only now and then: 4 sightings,
    # too few for an estimate. Its cell must still not count as safe to walk into.
    import math
    from maze_pusher import settings
    from maze_pusher.box_estimator import TagDetection
    from maze_pusher.geometry import Pose
    from maze_pusher.mission import Mission
    mission = Mission()
    mission.robot_cell = (3, 0)
    mission._safe = mission._searched_from = {(2, 0), (3, 0)}
    mission._search_origin = (2, 0)
    mission._lookouts_left = 5
    mission._round_since = 0.0
    bx, by = maze.cell_center((3, 1))  # straight north of the robot
    tag = maze.grid_to_map(Pose(bx, by - settings.BOX_SIZE / 2, -math.pi / 2))  # its south tag
    mission._detections = [TagDetection(settings.BLOCK_TAG, tag.x, tag.y, tag.theta, 1.0 + 0.1 * i) for i in range(4)]
    mission._update_estimates(0.0)
    assert "block" not in mission.estimates
    cell, _ = mission._next_lookout()
    assert cell != (3, 1)
    assert (3, 1) not in mission._safe
