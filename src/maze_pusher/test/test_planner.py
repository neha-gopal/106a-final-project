"""The planner column of the plan's test table (Section 9)."""
from maze_pusher import maze
from maze_pusher.planner import Move, count_pushes, plan, walk_path


def layout(name):
    return maze.LAYOUTS[name]["block"], maze.LAYOUTS[name]["obstacle"]


def pushes(moves):
    return [(m.box, m.direction) for m in moves if m.kind == "push"]


def test_walls_match_the_drawing():
    assert maze.blocked((0, 1), "N")       # wall between the rooms
    assert not maze.blocked((2, 1), "N")   # the corridor is open
    assert maze.blocked((2, 2), "W") and maze.blocked((2, 2), "E")
    assert maze.blocked((3, 4), "E")       # short wall, top right
    assert maze.blocked((0, 0), "S") and maze.blocked((4, 4), "E")


def test_L1_two_pushes_north():
    moves = plan(maze.START, *layout("L1"))
    assert pushes(moves) == [("block", "N"), ("block", "N")]


def test_L2_one_push_east_then_three_north():
    moves = plan(maze.START, *layout("L2"))
    assert pushes(moves) == [("block", "E")] + [("block", "N")] * 3


def test_L3_moves_the_obstacle_out_of_the_way():
    moves = plan(maze.START, *layout("L3"))
    assert count_pushes(moves) == 5
    assert ("obstacle", "E") in pushes(moves)
    assert pushes(moves)[-3:] == [("block", "N")] * 3


def test_L3_has_no_plan_if_the_obstacle_were_a_wall():
    block, obstacle = layout("L3")
    walls = {frozenset({obstacle, maze.neighbor(obstacle, d)}) for d in maze.DIRECTIONS}
    maze.WALL_EDGES |= walls
    try:
        assert plan(maze.START, block, None) is None
    finally:
        maze.WALL_EDGES -= walls


def test_L5_clears_the_obstacle_out_of_the_target():
    moves = plan(maze.START, *layout("L5"))
    assert count_pushes(moves) == 6
    assert pushes(moves)[:2] == [("obstacle", "N"), ("obstacle", "W")]  # up into the target, then off it
    assert pushes(moves)[2:] == [("block", "E")] + [("block", "N")] * 3


def test_walk_path_goes_around_boxes():
    path = walk_path((1, 1), (4, 1), occupied={(3, 1)})
    assert path is not None and len(path) == 5


def test_L4_is_unsolvable():
    assert plan(maze.START, *layout("L4")) is None


def test_nudge_replans_from_the_east_side():
    # L2 after its first push, with the block slid one cell east to (3, 1).
    moves = plan((1, 1), (3, 1), None)
    assert pushes(moves) == [("block", "W")] + [("block", "N")] * 3


def test_push_cost_does_not_change_the_answers():
    import maze_pusher.planner as planner
    for cost in (1, 2, 4, 5):
        planner.PUSH_COST = cost
        try:
            assert count_pushes(plan(maze.START, *layout("L1"))) == 2
            assert count_pushes(plan(maze.START, *layout("L2"))) == 4
            assert count_pushes(plan(maze.START, *layout("L3"))) == 5
            assert plan(maze.START, *layout("L4")) is None
        finally:
            planner.PUSH_COST = 3


def test_moves_are_simple_values():
    assert Move("walk", "N") == Move("walk", "N")
