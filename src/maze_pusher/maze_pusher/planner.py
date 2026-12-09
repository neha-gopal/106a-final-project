"""Push planner: A* over where the robot and the boxes are (plan Section 6).

A state is the robot's cell plus each box's cell. The robot tries a move
north, east, south, or west. If the next cell is free it walks there. If the
next cell holds a box, the move is a push: allowed only when the cell beyond
the box is free with no wall in between. Then the box moves one cell and the
robot takes its place. This is the box-pushing rule from the game Sokoban.

In L5 the robot must also leave the maze at the end, so the goal becomes
"block on the target and robot on the exit". The exit is outside the grid,
through the gap in the top wall: the robot may walk out there, but no box
can ever be pushed out.
"""
import heapq
from collections import deque
from dataclasses import dataclass

from maze_pusher import maze

WALK_COST = 1
PUSH_COST = 3  # pushes are slow and are where errors happen


@dataclass(frozen=True)
class Move:
    kind: str          # "walk" or "push"
    direction: str     # "N", "E", "S", or "W"
    box: str = ""      # for a push: "block" or "obstacle"


def plan(robot, block, obstacle=None, target=maze.TARGET, exit=None):
    """Cheapest list of Moves that gets the block onto target, or None if no plan exists.

    With exit given, the robot must also end on that cell (it walks out of the maze).
    """
    start = (robot, block, obstacle)

    def estimate(state):
        # The block needs at least this many pushes, so this never overestimates
        # (walking out to the exit only adds cost).
        (bc, br), (tc, tr) = state[1], target
        return PUSH_COST * (abs(bc - tc) + abs(br - tr))

    frontier = [(estimate(start), 0, 0, start)]
    came_from = {start: None}
    cost_so_far = {start: 0}
    tie = 0
    while frontier:
        _, cost, _, state = heapq.heappop(frontier)
        if state[1] == target and (exit is None or state[0] == exit):
            return _path(came_from, state)
        if cost > cost_so_far[state]:
            continue
        for move, nxt, step_cost in _moves(state, exit):
            new_cost = cost + step_cost
            if new_cost < cost_so_far.get(nxt, float("inf")):
                cost_so_far[nxt] = new_cost
                came_from[nxt] = (state, move)
                tie += 1
                heapq.heappush(frontier, (new_cost + estimate(nxt), new_cost, tie, nxt))
    return None


def _moves(state, exit=None):
    robot, block, obstacle = state
    for direction in maze.DIRECTIONS:
        nxt = maze.neighbor(robot, direction)
        if maze.blocked(robot, direction) and nxt != exit:  # the robot (never a box) may walk out the exit
            continue
        if nxt in (block, obstacle):
            box = "block" if nxt == block else "obstacle"
            other = obstacle if box == "block" else block
            beyond = maze.neighbor(nxt, direction)
            if maze.blocked(nxt, direction) or beyond == other:
                continue
            new = (nxt, beyond, obstacle) if box == "block" else (nxt, block, beyond)
            yield Move("push", direction, box), new, PUSH_COST
        else:
            yield Move("walk", direction), (nxt, block, obstacle), WALK_COST


def _path(came_from, state):
    moves = []
    while came_from[state] is not None:
        state, move = came_from[state]
        moves.append(move)
    return moves[::-1]


def walk_path(start, goal, occupied=()):
    """Shortest list of walk directions from start to goal, avoiding occupied cells. None if unreachable."""
    queue = deque([start])
    came_from = {start: None}
    while queue:
        cell = queue.popleft()
        if cell == goal:
            path = []
            while came_from[cell] is not None:
                cell, direction = came_from[cell]
                path.append(direction)
            return path[::-1]
        for direction in maze.DIRECTIONS:
            nxt = maze.neighbor(cell, direction)
            if maze.blocked(cell, direction) or nxt in occupied or nxt in came_from:
                continue
            came_from[nxt] = (cell, direction)
            queue.append(nxt)
    return None


def count_pushes(moves):
    return sum(1 for m in moves if m.kind == "push")


def describe(moves):
    """Short text like 'walk E E N, push block N N'."""
    if moves is None:
        return "no plan: unsolvable"
    parts, last = [], None
    for m in moves:
        label = "walk" if m.kind == "walk" else f"push {m.box}"
        if label != last:
            parts.append(label)
            last = label
        parts[-1] += f" {m.direction}"
    return ", ".join(parts)
