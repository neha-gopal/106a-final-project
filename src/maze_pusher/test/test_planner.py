"""The planner column of the plan's test table (Section 9)."""
from maze_pusher import maze
from maze_pusher.planner import Move, count_pushes, plan, walk_path


def layout(name):
    return maze.LAYOUTS[name]["block"], maze.LAYOUTS[name]["obstacle"]


def pushes(moves):
    return [(m.box, m.direction) for m in moves if m.kind == "push"]


def test_walls_match_the_drawing():
    assert maze.blocked((2, 0), "W") and maze.blocked((2, 0), "N")  # walls beside the entrance
    assert not maze.blocked((2, 0), "E")
    assert not maze.blocked((2, 1), "N")   # the way up to the middle row
    assert maze.blocked((1, 1), "W") and maze.blocked((1, 1), "E")
    assert maze.blocked((1, 2), "N") and not maze.blocked((1, 2), "S")
    assert maze.blocked((0, 1), "N") and maze.blocked((3, 1), "N")
    assert maze.blocked((1, 3), "E")
    assert maze.blocked((2, 0), "S") and maze.blocked((1, 3), "N")  # the gaps lead out of the grid
    assert maze.blocked((0, 0), "W") and maze.blocked((3, 3), "E")


def test_L1_one_push_south():
    moves = plan(maze.START, *layout("L1"))
    assert pushes(moves) == [("block", "S")]


def test_L3_moves_the_obstacle_out_of_the_way():
    moves = plan(maze.START, *layout("L3"))
    assert pushes(moves) == [("obstacle", "W"), ("block", "S")]


def test_L5_pushes_the_obstacle_north_then_leaves():
    moves = plan(maze.START, *layout("L5"), exit=maze.EXIT)
    assert pushes(moves) == [("obstacle", "N"), ("block", "S")]
    assert [(m.kind, m.direction) for m in moves[-5:]] == [("walk", d) for d in "NWNEN"]
    cell = maze.START
    for m in moves:
        cell = maze.neighbor(cell, m.direction)
    assert cell == maze.EXIT


def test_L3_has_no_way_out():
    # L3's obstacle can only go west into (0, 2), the one way to the exit, so
    # the block can be delivered but the robot can't leave. That's why L5 uses
    # different boxes.
    assert plan(maze.START, *layout("L3")) is not None
    assert plan(maze.START, *layout("L3"), exit=maze.EXIT) is None


def test_L3_has_no_plan_if_the_obstacle_were_a_wall():
    block, obstacle = layout("L3")
    walls = {frozenset({obstacle, maze.neighbor(obstacle, d)}) for d in maze.DIRECTIONS}
    maze.WALL_EDGES |= walls
    try:
        assert plan(maze.START, block, None) is None
    finally:
        maze.WALL_EDGES -= walls


def test_walk_path_goes_around_boxes():
    path = walk_path((2, 2), (3, 3), occupied={(3, 2)})
    assert path == ["N", "E"]
    assert walk_path(maze.START, (1, 2), occupied={(2, 2)}) is None  # the only way through is taken


def test_L4_is_unsolvable():
    assert plan(maze.START, *layout("L4")) is None


def test_push_cost_does_not_change_the_answers():
    import maze_pusher.planner as planner
    for cost in (1, 2, 4, 5):
        planner.PUSH_COST = cost
        try:
            assert count_pushes(plan(maze.START, *layout("L1"))) == 1
            assert count_pushes(plan(maze.START, *layout("L3"))) == 2
            assert plan(maze.START, *layout("L4")) is None
            assert count_pushes(plan(maze.START, *layout("L5"), exit=maze.EXIT)) == 2
        finally:
            planner.PUSH_COST = 3


def test_moves_are_simple_values():
    assert Move("walk", "N") == Move("walk", "N")
