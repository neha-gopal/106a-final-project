"""Mission tests: full runs in the simulator, plus edge cases in the mission logic."""
import math

import pytest

from maze_pusher import maze, settings
from maze_pusher.box_estimator import BoxEstimate, TagDetection
from maze_pusher.geometry import Pose
from maze_pusher.mission import TAGS, Mission
from maze_pusher.sim.runner import run


def check_done(layout, pushes):
    sim, mission = run(layout, seed=0)
    assert mission.result == "DONE", mission.events[-1]
    assert mission.pushes == pushes
    assert sim.block_error() < 0.05  # the ruler check
    assert not any("took too long" in text for _, text in mission.events)  # no stalled moves
    assert not any("stopped backing up" in text for _, text in mission.events)  # never backed toward a wall
    return sim, mission


def test_L1():
    check_done("L1", pushes=1)


def test_L3_moves_the_obstacle_first():
    check_done("L3", pushes=2)


def test_L5_clears_the_way_delivers_and_leaves():
    # the obstacle at (2, 2) hides the block until it is pushed north
    sim, mission = check_done("L5", pushes=2)
    assert any("out of the way" in text for _, text in mission.events)
    assert "left the maze" in mission.events[-1][1]
    assert maze.cell_of(sim.robot.x, sim.robot.y) == maze.EXIT


def test_L5_with_more_noise_really_leaves(monkeypatch):
    # with 1.25x noise, seed 127 used to say "left the maze" without reaching the exit
    from maze_pusher.sim import world
    for name in ("PUSH_SLIP", "ODOM_SCALE_STD", "AMCL_XY_STD", "AMCL_THETA_STD", "TAG_XY_STD", "TAG_YAW_STD",
                 "ROTATION_NOISE"):
        monkeypatch.setattr(world, name, getattr(world, name) * 1.25)
    sim, mission = run("L5", seed=127)
    assert mission.result == "DONE", mission.events[-1]
    assert maze.cell_of(sim.robot.x, sim.robot.y) == maze.EXIT
    assert sim.block_error() < 0.05


def test_L5_walks_out_after_the_block_is_on_target():
    mission = Mission(expect_obstacle=True, leave=True)
    mission.estimates["block"] = BoxEstimate(*maze.cell_center(maze.TARGET), 0.0, maze.TARGET, 10)
    mission.estimates["obstacle"] = BoxEstimate(*maze.cell_center((2, 3)), 0.0, (2, 3), 10)
    mission.robot_cell = (1, 1)
    mission.map_pose = maze.grid_to_map(Pose(*maze.cell_center((1, 1)), math.pi / 2))
    mission._plan_next()
    assert mission.result is None, mission.events[-1]
    assert mission.state == "LEAVE"
    assert [(m.kind, m.direction) for m in mission.plan] == [("walk", d) for d in "NWNEN"]


@pytest.mark.parametrize("gap", [0.25, 0.03])
def test_mission_back_up_stops_at_a_wall(gap):
    # at 25 cm the LiDAR sees the wall; at 3 cm it's too close, so the maze layout has to catch it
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
    # 7 cm off center but already in the target cell, so there is nothing to push
    from maze_pusher.box_estimator import BoxEstimate
    from maze_pusher.mission import Mission
    mission = Mission()
    x, y = maze.cell_center(maze.TARGET)
    mission.estimates["block"] = BoxEstimate(x + 0.07, y, 0.0, maze.TARGET, 10)
    mission._plan_next()
    assert mission.result == "DONE"
    assert "ruler" in mission.events[-1][1]


def test_never_shoves_a_box_it_cannot_see():
    # the obstacle at (1, 2) hides the block at (0, 2) from every cell the robot can reach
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
    # block starts 5 cm east of its cell center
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
    # only 4 sightings, too few for an estimate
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


def seen(name, x, y, psi_deg=0.0):
    """MIN_DETECTIONS tag readings of a box at grid (x, y), turned psi_deg."""
    theta = math.radians(psi_deg) - math.pi / 2  # one of its tags
    half = settings.BOX_SIZE / 2
    tag = maze.grid_to_map(Pose(x + half * math.cos(theta), y + half * math.sin(theta), theta))
    return [TagDetection(TAGS[name], tag.x, tag.y, tag.theta, 0.1 * (i + 1)) for i in range(settings.MIN_DETECTIONS)]


def check(mission, box, direction, start, end, x, y, psi_deg=0.0):
    """Run the after-push check for a push from start to end, with the box seen at grid (x, y)."""
    mission.state, mission.robot_cell = "CHECK", start
    mission._push = {"box": box, "dir": direction, "from": start, "to": end, "topup": False,
                     "line": maze.DIRECTIONS[direction]}
    mission._detections = seen(box, x, y, psi_deg)
    mission._finish_check()


def test_turned_obstacle_then_turned_block_in_target_is_done():
    # L3 where both boxes end up turned 20 deg. A turned block on the target still counts.
    mission = Mission(expect_obstacle=True)
    mission.estimates["block"] = BoxEstimate(*maze.cell_center((1, 1)), 0.0, (1, 1), 10)
    mission.estimates["obstacle"] = BoxEstimate(*maze.cell_center((1, 2)), 0.0, (1, 2), 10)
    check(mission, "obstacle", "W", (1, 2), (0, 2), *maze.cell_center((0, 2)), psi_deg=20)
    assert mission.result is None, mission.events[-1]
    check(mission, "block", "S", (1, 1), maze.TARGET, *maze.cell_center(maze.TARGET), psi_deg=20)
    assert mission.result == "DONE", mission.events[-1]


def test_block_that_stays_turned_stops_the_run():
    # a short push leaves the block turned 20 deg; the top-up should square it up
    mission = Mission()
    x, y = maze.cell_center((1, 1))
    check(mission, "block", "S", (1, 1), maze.TARGET, x, y - 0.12, psi_deg=20)
    assert mission.result is None, mission.events[-1]
    check(mission, "block", "S", (1, 1), maze.TARGET, x, y - 0.15, psi_deg=20)
    assert mission.result == "FAILED"
    assert "stayed turned" in mission.events[-1][1]


def test_short_push_gets_a_top_up():
    # moved only 15 cm, so it's still in its old cell
    mission = Mission()
    x, y = maze.cell_center((1, 1))
    check(mission, "block", "S", (1, 1), maze.TARGET, x, y - 0.15)
    assert mission.result is None, mission.events[-1]
    assert "topping up" in mission.events[-1][1]
    _, make = mission._steps[0]
    make()  # the top-up starts
    assert mission._push["topup"] and mission._push["to"] == maze.TARGET


def test_gives_up_when_moves_keep_taking_too_long():
    mission = Mission()
    mission.map_pose = maze.grid_to_map(Pose(*maze.cell_center(maze.START), 0.0))
    mission.state, mission._last_push_dir = "DRIVE_TO_PUSH", "S"
    mission._timed_out()
    assert mission.result is None
    assert mission._last_push_dir is None  # so the next push drives back onto its line first
    for _ in range(settings.MAX_TIMEOUTS - 1):
        mission._timed_out()
    assert mission.result == "FAILED"
    assert "took too long" in mission.events[-1][1]


def test_search_remembers_a_glimpse_from_earlier_in_the_round():
    # same 4 sightings as test_never_walks_into_a_cell_where_a_tag_was_seen, but 20 s old
    mission = Mission()
    mission.state = "FIND_BOXES"
    mission.robot_cell = (3, 0)
    mission._safe, mission._searched_from = {(2, 0), (3, 0)}, {(2, 0), (3, 0)}
    mission._search_origin = (2, 0)
    mission._lookouts_left = 5
    bx, by = maze.cell_center((3, 1))
    tag = maze.grid_to_map(Pose(bx, by - settings.BOX_SIZE / 2, -math.pi / 2))
    mission._detections = [TagDetection(settings.BLOCK_TAG, tag.x, tag.y, tag.theta, 1.0 + 0.1 * i) for i in range(4)]
    here = maze.grid_to_map(Pose(*maze.cell_center((3, 0)), math.pi / 2))
    mission.update(21.0, Pose(0.0, 0.0, 0.0), here)
    assert (3, 1) not in mission._safe
    assert not any("looking from cell (3, 1)" in text for _, text in mission.events)


def test_search_avoids_the_cell_a_lost_box_was_pushed_into():
    # block was pushed toward the target and never seen again
    mission = Mission()
    x, y = maze.cell_center((1, 1))
    mission.map_pose = maze.grid_to_map(Pose(x, y + 0.05, -math.pi / 2))
    mission.state, mission.robot_cell = "CHECK", (1, 1)
    mission._push = {"box": "block", "dir": "S", "from": (1, 1), "to": maze.TARGET, "topup": False, "line": (0, -1)}
    mission._extra_backups = 3  # backed up twice, then looked again facing the target
    mission._finish_check()
    assert mission.state == "FIND_BOXES", mission.events[-1]
    mission._next_lookout()
    assert maze.TARGET not in mission._safe
    # a short push could also have left it in the cell it started in
    assert mission._lost_cells() == {(1, 1), maze.TARGET}


def test_never_searches_from_inside_the_cell_the_box_went_into():
    # back-ups were cut short, so the robot is still in the target cell with the block too close to see
    mission = Mission()
    x, y = maze.cell_center(maze.TARGET)
    mission.map_pose = maze.grid_to_map(Pose(x, y + 0.10, -math.pi / 2))
    mission.state, mission.robot_cell = "CHECK", (1, 1)
    mission._push = {"box": "block", "dir": "S", "from": (1, 1), "to": maze.TARGET, "topup": True, "line": (0, -1)}
    mission._extra_backups = 2
    mission._finish_check()
    assert mission.result == "FAILED" and "right in front of the robot" in mission.events[-1][1]


def test_looks_again_facing_the_box_before_calling_it_lost():
    mission = Mission()
    x, y = maze.cell_center((1, 1))
    mission.map_pose = maze.grid_to_map(Pose(x, y + 0.25, -math.pi / 2))
    mission.state, mission.robot_cell = "CHECK", (1, 1)
    mission._push = {"box": "block", "dir": "S", "from": (1, 1), "to": maze.TARGET, "topup": False, "line": (0, -1)}
    mission._extra_backups = 2
    mission._finish_check()
    assert mission.state == "CHECK" and "facing the cell it should be in" in mission.events[-1][1]


def test_a_turn_that_did_not_happen_is_redone_then_given_up():
    # odom says the turn to north finished, but AMCL still has the robot facing east
    mission = Mission()
    mission.map_pose = maze.grid_to_map(Pose(*maze.cell_center((1, 2)), 0.0))
    mission._check_turn(math.pi / 2, tries=0)
    assert "stuck on a wall" in mission.events[-1][1]
    assert len(mission._steps) == 5  # one step away from the wall, then the four steps of a turn
    mission._steps.clear()
    mission._check_turn(math.pi / 2, tries=settings.TURN_RETRIES)
    assert mission.state == "RECOVER"
    mission._steps.clear()
    mission.map_pose = maze.grid_to_map(Pose(*maze.cell_center((1, 2)), math.pi / 2 + 0.05))
    mission._check_turn(math.pi / 2, tries=0)  # 3 degrees off is fine
    assert not mission._steps


def test_fence_stops_a_drive_into_the_blocks_cell():
    # drive started in (1, 1) and just crossed into the target cell, where the block is
    from maze_pusher.motion import Straight
    mission = Mission(expect_obstacle=True, leave=True)
    mission.estimates["block"] = BoxEstimate(*maze.cell_center(maze.TARGET), 0.0, maze.TARGET, 10)
    mission.state, mission._motion_cell = "LEAVE", (1, 1)
    mission._motion = Straight((0.0, 0.0), (1.0, 0.0), 0.15)
    x, y = maze.cell_center(maze.TARGET)
    mission.map_pose = maze.grid_to_map(Pose(x, y + 0.15, -math.pi / 2))
    assert mission._driving_into_a_box_cell()
    assert mission.state == "RECOVER" and "where a box is or should be" in mission.events[-1][1]


def test_only_done_when_amcl_says_the_robot_is_out():
    mission = Mission(expect_obstacle=True, leave=True)
    mission.estimates["block"] = BoxEstimate(*maze.cell_center(maze.TARGET), 0.0, maze.TARGET, 10)
    mission.state = "LEAVE"
    mission.map_pose = maze.grid_to_map(Pose(*maze.cell_center((0, 3)), 0.0))  # the walk out stopped early
    mission._next()
    assert mission.result is None and mission.state == "RECOVER"
    mission._steps.clear()
    mission.state = "LEAVE"
    mission.map_pose = maze.grid_to_map(Pose(*maze.cell_center(maze.EXIT), math.pi / 2))
    mission._next()
    assert mission.result == "DONE"


def test_looks_again_before_a_push_after_walking():
    # old estimate is 3 cm from where the block is seen now. The pose never changes here,
    # so if the robot tried to turn again the push would never start.
    from maze_pusher.planner import Move
    bx, by = maze.cell_center((1, 1))
    here = maze.grid_to_map(Pose(*maze.cell_center((1, 2)), -math.pi / 2))  # the push spot, facing south
    old = (bx - 0.01, by)
    cases = [((bx + 0.02, by), (bx + 0.02, by), "3.0 cm from where we thought"),  # seen: use the new spot
             (None, old, "pushing on the old estimate"),                          # not seen
             ((bx + 0.02, by - maze.CELL), old, "pushing on the old estimate")]   # seen in another cell
    for spot, expected, note in cases:
        mission = Mission()
        mission._detections = seen("block", *old)
        mission._update_estimates(0.0)
        mission.state, mission.robot_cell = "DRIVE_TO_PUSH", (1, 2)
        mission._queue_look_then_push(Move("push", "S", "block"))
        t = 10.0
        while mission.state != "PUSH" and t < 15.0:
            sightings = [d._replace(stamp=t) for d in seen("block", *spot)] if spot else []
            mission.update(t, Pose(0.0, 0.0, 0.0), here, sightings)
            t += 0.05
        assert mission.state == "PUSH", mission.events[-1]
        block = mission.estimates["block"]
        assert (block.x, block.y) == pytest.approx(expected, abs=1e-6)
        assert any(note in text for _, text in mission.events)
