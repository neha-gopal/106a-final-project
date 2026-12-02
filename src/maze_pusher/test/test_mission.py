"""Whole runs of our mission in the simulator: the plan's test table (Section 9)."""
from maze_pusher import maze
from maze_pusher.sim.runner import run


def check_done(layout, pushes):
    sim, mission = run(layout, seed=0)
    assert mission.result == "DONE", mission.events[-1]
    assert mission.pushes == pushes
    assert sim.block_error() < 0.05  # the ruler check


def test_L1():
    check_done("L1", pushes=1)


def test_L3_moves_the_obstacle_first():
    check_done("L3", pushes=2)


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
