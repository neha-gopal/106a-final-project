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
