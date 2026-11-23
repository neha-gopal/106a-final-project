"""Whole runs of our mission in the simulator: the plan's test table (Section 9)."""
from maze_pusher import maze
from maze_pusher.sim.runner import run


def check_done(layout, pushes, nudge=False):
    sim, mission = run(layout, seed=0, nudge=nudge)
    assert mission.result == "DONE", mission.events[-1]
    assert mission.pushes == pushes
    assert sim.block_error() < 0.05  # the ruler check


def test_L1():
    check_done("L1", pushes=2)


def test_L2():
    check_done("L2", pushes=4)


def test_L3_moves_the_obstacle_first():
    check_done("L3", pushes=5)


def test_L4_says_unsolvable_without_pushing():
    sim, mission = run("L4", seed=0)
    assert mission.result == "UNSOLVABLE"
    assert mission.pushes == 0
    assert sim.boxes["block"].x == maze.cell_center((2, 0))[0]


def test_nudge_replans():
    check_done("L2", pushes=5, nudge=True)  # 1 east, then 1 west and 3 north after the nudge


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
