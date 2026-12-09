"""The whole task as one state machine (plan Section 8).

    LOCALIZE -> FIND_BOXES -> PLAN -> DRIVE_TO_PUSH -> PUSH -> CHECK -> PLAN ...
    ending in DONE, UNSOLVABLE, or FAILED.

PLAN is the hub: it replans from each box's last measured cell. After every
push the robot backs up, re-measures the box, and decides: carry on, top up a
short push, replan, or stop. Every problem leads either to a re-measure and
replan or to a logged stop, never to a guess.

There is no ROS in here. Call update() about 20 times a second with the
robot's odometry pose, its map pose (AMCL), any new tag detections, and the
gap the LiDAR sees behind the robot, and send back the (v, w) it returns.
The ROS node and the simulator both do this.
"""
import math

from maze_pusher import box_estimator, maze, planner, settings
from maze_pusher.geometry import Pose, compose, invert, wrap
from maze_pusher.motion import BackUp, Straight, Turn, Wait, rear_gap

TAGS = {"block": settings.BLOCK_TAG, "obstacle": settings.OBSTACLE_TAG}

# Can the camera read a tag on a box in the next cell? From this cell's center,
# that tag is one cell minus half a box ahead of base_link (38 cm). Keep 5 cm to
# spare for where the robot really stops: 33 cm. If not, an unseen next cell
# might hold a box, so the search never walks into it (and fails instead).
NEXT_CELL_VISIBLE = settings.TAG_MIN_X <= maze.CELL - settings.BOX_SIZE / 2 - 0.05


class Do:
    """A step that runs a function and finishes at once."""

    def __init__(self, function):
        function()
        self.done = True

    def step(self, pose, dt):
        return 0.0, 0.0


class Mission:
    def __init__(self, expect_obstacle=False):
        self.needed = ["block"] + (["obstacle"] if expect_obstacle else [])
        self.state = "LOCALIZE"
        self.result = None          # "DONE", "UNSOLVABLE", or "FAILED" when finished
        self.estimates = {}         # box name -> BoxEstimate, grid frame
        self.robot_cell = maze.START
        self.plan = None            # list of planner.Move, starting from plan_start
        self.plan_start = maze.START
        self.pushes = 0
        self.corrections = 0        # top-ups plus replans after a surprise (plan Section 7)
        self.want_still_scan = False  # set after each turn; the ROS node then asks AMCL to update from a still scan
        self.log = []               # one row per push, for results/
        self.events = []            # (time, text), for the terminal and the viewer
        self.time = 0.0
        self.odom = Pose(0.0, 0.0, 0.0)
        self.map_pose = Pose(0.0, 0.0, 0.0)
        self._detections = []
        self._steps = []
        self._motion = None
        self._deadline = math.inf
        self._push = None
        self._topups = 0
        self._block_turned = False  # the block was turned after its last push, so its next push must square it
        self._timeouts = 0          # moves that took too long, this run
        self._search_rounds = 0     # one at the start, plus one each time a box goes missing
        self._round_since = 0.0     # when this search round began
        self._lookouts_left = 0
        self._safe = set()          # cells seen to be empty this round: safe to walk through
        self._searched_from = set()
        self._search_origin = maze.START
        self._lost_at = {}          # box name -> the cell it was pushed into just before it went missing
        self._last_push_dir = None
        self._check_since = 0.0
        self._look_since = 0.0      # when the look before a push began
        self._extra_backups = 0
        self._search_since = 0.0
        self.rear_gap = math.inf      # m from the robot's back to the nearest wall behind it (LiDAR)

    # ---- Called every control tick ----

    def update(self, t, odom, map_pose, detections=(), rear_gap=math.inf):
        dt = min(max(0.0, t - self.time), 0.2) if self.time else 0.05  # a held-up tick doesn't skip ahead
        self.time, self.odom, self.map_pose, self.rear_gap = t, odom, map_pose, rear_gap
        self._detections.extend(detections)
        oldest = t - 15.0
        if self.state in ("FIND_BOXES", "LOOKOUT"):
            oldest = min(oldest, self._round_since)  # a search remembers every sighting since its round began
        self._detections = [d for d in self._detections if d.stamp >= oldest]
        if self.result:
            return 0.0, 0.0
        for _ in range(20):
            if self._motion is None:
                if not self._steps:
                    self._next()
                    if self.result or not self._steps:
                        return 0.0, 0.0
                seconds, make = self._steps.pop(0)
                self._motion = make()
                self._deadline = t + seconds
            if t > self._deadline:
                self._timed_out()
                continue
            v, w = self._motion.step(odom, dt)
            if not self._motion.done:
                return v, w
            self._motion = None
        return 0.0, 0.0

    # ---- What to do when the queued steps run out ----

    def _next(self):
        if self.state == "LOCALIZE":
            self._event("waiting for localization to settle")
            self._queue_wait(2.0)
            self.state = "LOCALIZE_WAIT"
        elif self.state == "LOCALIZE_WAIT":
            self._start_search()
        elif self.state == "LOOKOUT":
            self._start_search(new_round=False)
        elif self.state == "FIND_BOXES":
            self._finish_search()
        elif self.state == "PLAN":
            self._plan_next()
        elif self.state in ("DRIVE_TO_PUSH", "PUSH"):
            self._start_check()
        elif self.state == "CHECK":
            self._finish_check()
        elif self.state == "RECOVER":
            self.state = "PLAN"
            self._plan_next()

    # ---- FIND_BOXES ----

    def _start_search(self, new_round=True):
        """Turn to each heading that could show something new, pausing at each to collect detections."""
        self.state = "FIND_BOXES"
        if new_round:
            self._search_rounds += 1
            self._lookouts_left = settings.MAX_LOOKOUTS
            self._safe = {self.robot_cell}
            self._searched_from = set()
            self._search_origin = self.robot_cell
            self._round_since = self.time
        self._searched_from.add(self.robot_cell)
        self._last_push_dir = None  # turning around breaks any straight line of pushes
        self._search_since = self.time
        self._event(f"looking for the {', '.join(self._missing()) or 'boxes'}")
        now = self.grid_pose().theta
        headings = [h for h in self._LOOK_HEADINGS if self._worth_looking(self.robot_cell, h)]
        for heading in sorted(headings, key=lambda h: (h - now + math.pi / 12) % (2 * math.pi)):  # one sweep, one way round
            self._queue_turn(heading)
            self._queue_wait(settings.SEARCH_PAUSE)
            self._steps.append((1.0, lambda: Do(self._stop_search_if_found)))

    # Every 30 degrees: the four straight directions, and two headings between
    # each pair of them. The camera sits ahead of the wheels, so turning 15
    # degrees either side of a diagonal swings it sideways, and a box seen past
    # the end of a wall often shows only from one of the two.
    _LOOK_HEADINGS = [k * math.pi / 6 for k in range(12)]

    def _worth_looking(self, cell, heading):
        """Skip a heading that faces only walls or only cells already known to be empty.

        Straight along a corridor the camera sees every cell up to the next wall;
        if all of them are known empty, there is nothing new. Between two straight
        directions it sees past the corner between them; if both are walls, it
        sees only the corner.
        """
        k = round(heading / (math.pi / 6)) % 12
        straight = ["E", "N", "W", "S"]
        if k % 3 != 0:
            a, b = straight[k // 3], straight[(k // 3 + 1) % 4]
            corner = maze.neighbor(maze.neighbor(cell, a), b)
            return maze.inside(corner) and not (maze.blocked(cell, a) and maze.blocked(cell, b))
        d = straight[k // 3]
        while not maze.blocked(cell, d):
            cell = maze.neighbor(cell, d)
            if cell not in self._safe:
                return True
        return False

    def _stop_search_if_found(self):
        self._update_estimates(self._search_since)
        if not self._missing():
            self._steps.clear()

    def _finish_search(self):
        self._update_estimates(self._search_since)
        missing = self._missing()
        if not missing:
            for name in self.needed:
                e = self.estimates[name]
                self._event(f"found the {name} in cell {e.cell}")
            self.state = "PLAN"
            self._plan_next()
            return
        lookout, path = self._next_lookout()
        if lookout is not None:
            self._lookouts_left -= 1
            self._event(f"still missing the {', '.join(missing)}; looking from cell {lookout}")
            self._queue_walk(path)
            self._steps.append((1.0, lambda c=lookout: Do(lambda: setattr(self, "robot_cell", c))))
            self.state = "LOOKOUT"  # search again when the walk is done
            return
        hint = "" if NEXT_CELL_VISIBLE else " (the camera can't read a tag in the next cell; tilt it down, see TAG_MIN_X)"
        self._fail(f"could not find the {', '.join(missing)}{hint}")

    def _next_lookout(self):
        """Pick the next cell to search from, like exploring a dark room. Three rules:

        1. The robot just turned in place and didn't see the box, so the box
           isn't in any open cell next to it (it would have been seen up close).
           Those cells are safe. A cell where a tag was seen even once this
           round doesn't count: a box at the edge of the picture may read only
           now and then. Neither does the cell a box was pushed into just
           before it went missing: it's probably still there, just unseen.
        2. Walk only through safe cells. Any other cell might hold the hidden
           box, and walking into it would shove the box blind.
        3. Look next from the safe cell closest to where this search round began,
           so the robot searches outward in rings. Ties go to the shorter walk.
        """
        occupied = {e.cell for e in self.estimates.values()}
        occupied |= {cell for name, cell in self._lost_at.items() if name in self._missing()}
        for tag in TAGS.values():  # a box seen even once this round, too few times to trust, might still be there
            e = box_estimator.estimate(self._detections, tag, self._round_since)
            if e is not None:
                occupied.add(e.cell)
        here = self.robot_cell
        for d in maze.DIRECTIONS:                                   # rule 1
            cell = maze.neighbor(here, d)
            if NEXT_CELL_VISIBLE and not maze.blocked(here, d) and cell not in occupied:
                self._safe.add(cell)
        if self._lookouts_left <= 0:
            return None, None
        all_cells = {(c, r) for c in range(maze.SIZE) for r in range(maze.SIZE)}
        unsafe = (all_cells - self._safe) | occupied
        ox, oy = self._search_origin
        options = []
        for cell in self._safe - self._searched_from - occupied:
            path = planner.walk_path(here, cell, unsafe)               # rule 2
            if path is not None:
                rings = abs(cell[0] - ox) + abs(cell[1] - oy)         # rule 3
                options.append((rings, len(path), cell, path))
        if not options:
            return None, None
        _, _, cell, path = min(options)
        return cell, path

    # ---- PLAN and DRIVE_TO_PUSH ----

    def _plan_next(self):
        missing = self._missing()
        if missing:
            if self._search_rounds >= 3:
                self._fail(f"lost the {', '.join(missing)}")
            else:
                self.robot_cell = maze.cell_of(*self.grid_pose()[:2])
                self._start_search()
            return
        block = self.estimates["block"]
        if block.cell == maze.TARGET:
            # Already in the target cell. If it is still over 5 cm off, the error is
            # sideways or in the estimate, and no push from here can fix it.
            note = ""
            if self._target_error() > settings.DONE_TOLERANCE:
                note = " (over 5 cm by our estimate; check it with the ruler)"
            self._finish("DONE", f"block is {100 * self._target_error():.1f} cm from the target center{note}")
            return
        if self.pushes >= settings.MAX_PUSHES:
            self._fail("too many pushes")
            return
        obstacle = self.estimates.get("obstacle")
        cells = [block.cell] + ([obstacle.cell] if obstacle else [])
        if self.robot_cell in cells:
            self._fail(f"a box estimate is on the robot's own cell {self.robot_cell}")
            return
        self.plan_start = self.robot_cell
        self.plan = planner.plan(self.robot_cell, block.cell, obstacle.cell if obstacle else None)
        if self.plan is None:
            self._finish("UNSOLVABLE", "no sequence of pushes can get the block to the target")
            return
        if not self.plan or all(move.kind == "walk" for move in self.plan):
            self._fail("the plan has no push in it")
            return
        self._event(f"plan: {planner.describe(self.plan)}")
        walks = []
        for move in self.plan:
            if move.kind == "push":
                break
            walks.append(move.direction)
        push = self.plan[len(walks)]
        self.state = "DRIVE_TO_PUSH"
        same_line = not walks and push.direction == self._last_push_dir
        if same_line:
            self._queue_push(push)  # the check just measured the box from right here
        else:
            self._queue_go_to_cell_center()
            self._queue_walk(walks)
            self._queue_look_then_push(push)

    def _queue_go_to_cell_center(self):
        """Drive to the center of the robot's planner cell (it may have backed up behind it)."""
        center = maze.cell_center(self.robot_cell)
        pose = self.grid_pose()
        distance = math.hypot(center[0] - pose.x, center[1] - pose.y)
        if distance < 0.02:
            return
        heading = math.atan2(center[1] - pose.y, center[0] - pose.x)
        if abs(wrap(heading - pose.theta)) > math.radians(20):
            self._queue_turn(heading)
        self._queue_straight(lambda: (self.grid_pose().x, self.grid_pose().y), center, settings.WALK_SPEED)

    def _queue_walk(self, directions):
        """Walk cell to cell, turning only at cell centers, one straight move per run."""
        cell, i = self.robot_cell, 0
        while i < len(directions):
            d = directions[i]
            while i < len(directions) and directions[i] == d:
                cell = maze.neighbor(cell, d)
                i += 1
            self._queue_turn(maze.HEADINGS[d])
            end = maze.cell_center(cell)
            self._queue_straight(lambda: (self.grid_pose().x, self.grid_pose().y), end, settings.WALK_SPEED)
        self._steps.append((1.0, lambda c=cell: Do(lambda: setattr(self, "robot_cell", c))))

    def _queue_look_then_push(self, move):
        """Face down the push, stand still, measure the box again, then push.

        The box's estimate may be from before the walk over, and AMCL can drift
        a few cm in the turns on the way. Measured from the push spot, the box
        and the robot share one AMCL pose, so its error cancels out of the push
        line. Facing straight down the push also means a wrong camera distance
        only moves the box along the push, not sideways, and where the push
        stops doesn't depend on that. The robot doesn't turn again before
        pushing: every turn ends with an AMCL still-scan update, which would
        land between the look and the push. The point-offset law takes care of
        the line's small lean instead.
        """
        self._queue_turn(maze.HEADINGS[move.direction])
        self._steps.append((1.0, lambda: Do(lambda: setattr(self, "_look_since", self.time))))
        self._queue_wait(settings.LOOK_TIME)
        self._steps.append((1.0, lambda: Do(lambda: self._push_after_look(move))))

    def _push_after_look(self, move):
        """Use the new look if it found the box in the planned cell; otherwise keep the old estimate."""
        old = self.estimates[move.box]
        fresh = box_estimator.estimate(self._detections, TAGS[move.box], self._look_since, settings.MIN_DETECTIONS)
        if fresh is not None and fresh.cell == old.cell:
            moved = 100 * math.hypot(fresh.x - old.x, fresh.y - old.y)
            self._event(f"looked again: the {move.box} was {moved:.1f} cm from where we thought")
            self.estimates[move.box] = fresh
        else:
            self._event(f"looked again but didn't see the {move.box} in {old.cell}; pushing on the old estimate")
        self._queue_push(move, turn=False)

    def _queue_push(self, move, topup=False, turn=True):
        """Push one box one cell, along a line through its measured center.

        The line aims at the next cell's center, so a box sitting off to one
        side gets steered back, but it tilts at most MAX_PUSH_TILT_DEG from the
        grid. A small 2 inch box hit at a steep angle spins away, and a few cm
        of camera error would otherwise tilt the whole push. A top-up, or a
        push right after a look (turn=False), starts without turning.
        """
        box = self.estimates[move.box]
        from_cell = box.cell if not topup else self._push["from"]
        to_cell = maze.neighbor(from_cell, move.direction) if not topup else self._push["to"]
        target = maze.cell_center(to_cell)
        grid = maze.HEADINGS[move.direction]
        tilt = wrap(math.atan2(target[1] - box.y, target[0] - box.x) - grid)
        limit = math.radians(settings.MAX_PUSH_TILT_DEG)
        heading = grid + max(-limit, min(limit, tilt))
        dx, dy = math.cos(heading), math.sin(heading)
        short = settings.TOPUP_SHORT if topup else settings.PUSH_SHORT
        stop = settings.BODY_FRONT + settings.BOX_SIZE / 2 + short
        reach = (target[0] - box.x) * dx + (target[1] - box.y) * dy - stop
        end = (box.x + reach * dx, box.y + reach * dy)

        def line_start():
            p = self.grid_pose()
            along = (p.x - box.x) * dx + (p.y - box.y) * dy
            return box.x + along * dx, box.y + along * dy

        def begin():
            self.state = "PUSH"
            self._push = {"box": move.box, "dir": move.direction, "from": from_cell, "to": to_cell,
                          "topup": topup, "line": (dx, dy)}
            if topup:
                self._topups += 1
                self.corrections += 1
            else:
                self.pushes += 1
                self._topups = 0
            self._last_push_dir = move.direction
            kind = "top-up" if topup else f"push {self.pushes}"
            self._event(f"{kind}: {move.box} {move.direction} from {from_cell} to {to_cell}")

        if turn and not topup:
            self._queue_turn(heading)
        self._steps.append((1.0, lambda: Do(begin)))
        self._queue_straight(line_start, end, settings.PUSH_SPEED)

    # ---- CHECK ----

    def _start_check(self):
        push = self._push
        self.state = "CHECK"
        self.robot_cell = push["from"]
        center = maze.cell_center(push["from"])
        dx, dy = maze.DIRECTIONS[push["dir"]]
        pose = self.grid_pose()
        back = max(0.05, (pose.x - center[0]) * dx + (pose.y - center[1]) * dy + settings.BACKUP_MARGIN)
        self._extra_backups = 0
        self._steps.append((1.0, lambda: Do(lambda: setattr(self, "_check_since", self.time))))
        self._queue_back_up(back)
        self._queue_wait(settings.LOOK_TIME)

    def _finish_check(self):
        push = self._push
        name = push["box"]
        self._update_estimates(self._check_since)
        fresh = box_estimator.estimate(self._detections, TAGS[name], self._check_since, settings.MIN_DETECTIONS)
        if fresh is None:
            if self._extra_backups < 2:
                self._extra_backups += 1
                self._event(f"can't see the {name} yet; backing up a little more")
                self._queue_back_up(settings.RECOVER_BACKUP)
                self._queue_wait(settings.LOOK_TIME)
                return
            self._event(f"lost the {name}; searching")
            self.estimates.pop(name, None)
            self._lost_at[name] = push["to"]  # so the search won't walk into it blind
            self.corrections += 1
            self.state = "PLAN"
            self._plan_next()
            return
        self.estimates[name] = fresh
        expected = push["to"]
        dx, dy = maze.DIRECTIONS[push["dir"]]
        cx, cy = maze.cell_center(expected)
        shortfall = (cx - fresh.x) * dx + (cy - fresh.y) * dy
        turned = abs(math.degrees(fresh.psi)) > settings.TURNED_LIMIT_DEG
        self.log.append({
            "time": round(self.time, 2), "push": self.pushes, "box": name,
            "kind": "top-up" if push["topup"] else "push", "direction": push["dir"],
            "planned_cell": expected, "measured_cell": fresh.cell,
            "x": round(fresh.x, 4), "y": round(fresh.y, 4),
            "rotation_deg": round(math.degrees(fresh.psi), 1), "shortfall_cm": round(100 * shortfall, 1),
        })
        needs_topup = shortfall > settings.SHORTFALL_NOISE and self._topups < settings.MAX_TOPUPS
        if name == "block" and fresh.cell == maze.TARGET:
            # On the target: finish, however the block is turned.
            if expected == maze.TARGET and needs_topup:
                self._queue_topup()
                return
            note = ""
            if self._target_error() > settings.DONE_TOLERANCE:
                # Not short, so the error is sideways or in the estimate; another push can't fix it.
                note = " (over 5 cm by our estimate; check it with the ruler)"
            self._finish("DONE", f"block is {100 * self._target_error():.1f} cm from the target center{note}")
            return
        if name == "block":
            # A turned block should come back square after its next push. If it doesn't, stop.
            if turned and self._block_turned:
                self._fail(f"the block stayed turned {math.degrees(fresh.psi):.0f} degrees")
                return
            self._block_turned = turned

        if fresh.cell == push["from"] and self._topups < settings.MAX_TOPUPS:
            # It moved less than half a cell. A top-up aims at the same cell center, so it finishes the push.
            self._queue_topup()
            return
        if fresh.cell != expected:
            self.corrections += 1
            self._event(f"the {name} ended in {fresh.cell}, not {expected}: replanning")
            self.state = "PLAN"
            self._plan_next()
            return
        if needs_topup and self._direction_changes_next():
            self._queue_topup()
            return
        self.state = "PLAN"
        self._plan_next()

    def _direction_changes_next(self):
        obstacle = self.estimates.get("obstacle")
        moves = planner.plan(self.robot_cell, self.estimates["block"].cell, obstacle.cell if obstacle else None)
        nxt = next((m for m in moves or [] if m.kind == "push"), None)
        return nxt is None or nxt.direction != self._push["dir"] or nxt.box != self._push["box"]

    def _queue_topup(self):
        self._event(f"the {self._push['box']} stopped short; topping up")
        self._queue_push(planner.Move("push", self._push["dir"], self._push["box"]), topup=True)

    # ---- Problems ----

    def _timed_out(self):
        self._steps.clear()
        self._motion = None
        self.corrections += 1
        self._timeouts += 1
        self._last_push_dir = None  # it may be off its line now, so the next push re-centers first
        if self._timeouts >= settings.MAX_TIMEOUTS:
            self._fail(f"{self._timeouts} moves took too long; the robot may be stuck")
            return
        if self.state == "PUSH":
            self._event("push took too long; checking the box")
            self._start_check()
        else:
            self._event(f"move took too long in {self.state}; backing up and replanning")
            self.state = "RECOVER"
            self.robot_cell = maze.cell_of(*self.grid_pose()[:2])
            self._queue_back_up(settings.RECOVER_BACKUP)

    def _fail(self, reason):
        self._finish("FAILED", reason)

    def _finish(self, result, reason):
        self.result, self.state = result, result
        self._steps.clear()
        self._motion = None
        self._event(f"{result}: {reason}")

    # ---- Helpers ----

    def grid_pose(self):
        return maze.map_to_grid(self.map_pose)

    def _odom_from_grid(self):
        """The transform that takes grid-frame points into the odom frame right now."""
        return compose(self.odom, invert(self.grid_pose()))

    def _to_odom(self, point):
        p = compose(self._odom_from_grid(), Pose(point[0], point[1], 0.0))
        return p.x, p.y

    def _queue_turn(self, grid_heading):
        """Turn in place, then stand still while AMCL updates from a still scan.

        Every drive and push starts right after a turn and takes its goal from
        AMCL's pose at that moment. The scans taken while turning are smeared,
        and AMCL won't update again until the robot moves, so the ROS node asks
        AMCL for one more update from the scan of the robot standing still.
        """
        def make():
            offset = self.odom.theta - self.grid_pose().theta
            return Turn(wrap(grid_heading + offset))
        self._steps.append((math.pi / settings.TURN_RATE + 5.0, make))
        self._steps.append((1.0, lambda: Do(lambda: setattr(self, "want_still_scan", True))))
        self._queue_wait(settings.STILL_SCAN_TIME)

    def _queue_straight(self, start, end, speed):
        """start is a function giving the grid-frame start point when the move begins."""
        def make():
            s = start()
            return Straight(self._to_odom(s), self._to_odom(end), speed)
        length_guess = 2.0
        self._steps.append((length_guess / speed + 5.0, make))

    def _queue_back_up(self, distance):
        self._steps.append((distance / settings.BACKUP_SPEED * 2 + 3.0,
                            lambda: BackUp(self.odom, distance, self._wall_behind)))

    def _wall_behind(self):
        """True if a wall is within WALL_STOP of the robot's back.

        On 12/5 the robot backed into a wall it couldn't see. Two checks, and
        the nearer wall wins. The LiDAR sees the real walls, but nothing closer
        than 16 cm, so it misses a wall that is already under 5 cm behind the
        back. The maze layout says where the walls are, seen from where AMCL
        says the robot is (each wall point moved into base_link). AMCL can be
        a few cm off sideways, which would put a corridor's side wall behind
        the robot, so the layout check only counts walls near the middle of
        its back. Stopping short is always safe: the next step either sees the
        box from here or replans.
        """
        g = self.grid_pose()
        c, s = math.cos(g.theta), math.sin(g.theta)
        known = rear_gap([(c * (x - g.x) + s * (y - g.y), -s * (x - g.x) + c * (y - g.y))
                          for x, y in maze.WALL_POINTS], side=-settings.MAP_SIDE_ERROR)
        gap = min(self.rear_gap, known)
        if gap >= settings.WALL_STOP:
            return False
        self._event(f"wall {100 * gap:.0f} cm behind the robot: stopped backing up")
        return True

    def _queue_wait(self, seconds):
        self._steps.append((seconds + 1.0, lambda: Wait(seconds)))

    def _update_estimates(self, since):
        for name in ("block", "obstacle"):
            e = box_estimator.estimate(self._detections, TAGS[name], since, settings.MIN_DETECTIONS)
            if e is not None:
                self.estimates[name] = e

    def _missing(self):
        return [n for n in self.needed if n not in self.estimates]

    def _target_error(self):
        b = self.estimates["block"]
        tx, ty = maze.cell_center(maze.TARGET)
        return math.hypot(b.x - tx, b.y - ty)

    def _event(self, text):
        self.events.append((round(self.time, 1), text))

    def summary(self):
        return {"result": self.result, "pushes": self.pushes, "corrections": self.corrections,
                "time": round(self.time, 1), "reason": self.events[-1][1] if self.events else ""}
