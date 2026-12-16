"""Mission state machine (no ROS). The ROS node and the simulator call update() at ~20 Hz.

LOCALIZE -> FIND_BOXES -> PLAN -> DRIVE_TO_PUSH -> PUSH -> CHECK -> PLAN ... until DONE,
UNSOLVABLE, or FAILED. In L5, PLAN goes to LEAVE once the block is on the target.
"""
import math

from maze_pusher import box_estimator, maze, planner, settings
from maze_pusher.geometry import Pose, compose, invert, wrap
from maze_pusher.motion import BackUp, Straight, Turn, Wait, rear_gap

TAGS = {"block": settings.BLOCK_TAG, "obstacle": settings.OBSTACLE_TAG}

# Can the camera read a tag on a box in the next cell? From a cell center that tag is
# about 38 cm ahead, and we keep 5 cm of slack for where the robot stops. If not, the
# search can't treat neighboring cells as empty.
NEXT_CELL_VISIBLE = settings.TAG_MIN_X <= maze.CELL - settings.BOX_SIZE / 2 - 0.05


class Do:
    """A step that runs a function and finishes at once."""

    def __init__(self, function):
        function()
        self.done = True

    def step(self, pose, dt):
        return 0.0, 0.0


class Mission:
    def __init__(self, expect_obstacle=False, leave=False):
        self.needed = ["block"] + (["obstacle"] if expect_obstacle else [])
        self.exit = maze.EXIT if leave else None  # L5 only
        self.state = "LOCALIZE"
        self.result = None          # "DONE", "UNSOLVABLE", or "FAILED" when finished
        self.estimates = {}         # box name -> BoxEstimate, grid frame
        self.robot_cell = maze.START
        self.plan = None            # list of planner.Move, starting from plan_start
        self.plan_start = maze.START
        self.pushes = 0
        self.corrections = 0        # top-ups + replans
        self.want_still_scan = False  # ROS node sees this and asks AMCL for an update
        self.log = []               # one row per push; mission_node saves it as a CSV
        self.events = []            # (time, text)
        self.time = 0.0
        self.odom = Pose(0.0, 0.0, 0.0)
        self.map_pose = Pose(0.0, 0.0, 0.0)
        self._detections = []
        self._steps = []
        self._motion = None
        self._deadline = math.inf
        self._push = None
        self._topups = 0
        self._block_turned = False  # block was rotated after its last push
        self._timeouts = 0          # timeouts and other recoveries
        self._search_rounds = 0     # 1 at start, +1 each time a box goes missing
        self._round_since = 0.0
        self._lookouts_left = 0
        self._safe = set()          # cells seen empty this round
        self._searched_from = set()
        self._search_origin = maze.START
        self._lost_at = {}          # box name -> {from, to} cells of its last push
        self._motion_cell = None    # cell the current motion started in
        self._last_push_dir = None
        self._check_since = 0.0
        self._look_since = 0.0
        self._extra_backups = 0
        self._search_since = 0.0
        self.rear_gap = math.inf      # m, from the LiDAR

    # ---- Called every control tick ----

    def update(self, t, odom, map_pose, detections=(), rear_gap=math.inf):
        dt = min(max(0.0, t - self.time), 0.2) if self.time else 0.05  # cap dt after a late tick
        self.time, self.odom, self.map_pose, self.rear_gap = t, odom, map_pose, rear_gap
        self._detections.extend(detections)
        oldest = t - 15.0
        if self.state in ("FIND_BOXES", "LOOKOUT"):
            oldest = min(oldest, self._round_since)  # keep every sighting from this search round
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
                self._motion_cell = maze.cell_of(*self.grid_pose()[:2])
            if t > self._deadline:
                self._timed_out()
                continue
            if self._driving_into_a_box_cell():
                continue
            v, w = self._motion.step(odom, dt)
            if not self._motion.done:
                return v, w
            self._motion = None
        return 0.0, 0.0

    # ---- State transitions (when the step queue is empty) ----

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
            self.robot_cell = maze.cell_of(*self.grid_pose()[:2])
            self.state = "PLAN"
            self._plan_next()
        elif self.state == "LEAVE":
            here = maze.cell_of(*self.grid_pose()[:2])
            if here == self.exit:
                self._finish("DONE", f"left the maze; {self._target_text()}")
            else:
                self._went_wrong(f"the walk out ended in cell {here}, not the exit")

    # ---- FIND_BOXES ----

    def _start_search(self, new_round=True):
        """Turn through each useful heading and pause at each to collect detections."""
        self.state = "FIND_BOXES"
        if new_round:
            self._search_rounds += 1
            self._lookouts_left = settings.MAX_LOOKOUTS
            self._safe = {self.robot_cell}
            self._searched_from = set()
            self._search_origin = self.robot_cell
            self._round_since = self.time
        self._searched_from.add(self.robot_cell)
        self._last_push_dir = None  # next push has to re-center after this
        self._search_since = self.time
        self._event(f"looking for the {', '.join(self._missing()) or 'boxes'}")
        now = self.grid_pose().theta
        headings = [h for h in self._LOOK_HEADINGS if self._worth_looking(self.robot_cell, h)]
        for heading in sorted(headings, key=lambda h: (h - now + math.pi / 12) % (2 * math.pi)):  # one sweep, starting near the current heading
            self._queue_turn(heading)
            self._queue_wait(settings.SEARCH_PAUSE)
            self._steps.append((1.0, lambda: Do(self._stop_search_if_found)))

    # every 30 deg. The camera is ahead of the wheels, so a box past the end of a
    # wall often shows up at only one of the two in-between headings
    _LOOK_HEADINGS = [k * math.pi / 6 for k in range(12)]

    def _worth_looking(self, cell, heading):
        """False if the heading only faces walls or cells already known to be empty."""
        k = round(heading / (math.pi / 6)) % 12
        straight = ["E", "N", "W", "S"]
        if k % 3 != 0:  # in between: only useful if it can see past the corner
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
        if self._clear_the_way():
            return
        hint = "" if NEXT_CELL_VISIBLE else " (the camera can't read a tag in the next cell; tilt it down, see TAG_MIN_X)"
        self._fail(f"could not find the {', '.join(missing)}{hint}")

    def _next_lookout(self):
        """Next cell to search from and the path there, or (None, None).

        Only walks through safe cells, since any other cell might hold the missing box.
        """
        occupied = self._maybe_occupied()
        here = self.robot_cell
        # we just turned in place without seeing it, so open neighbors are empty
        for d in maze.DIRECTIONS:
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
            path = planner.walk_path(here, cell, unsafe)
            if path is not None:
                rings = abs(cell[0] - ox) + abs(cell[1] - oy)  # search outward from where the round began
                options.append((rings, len(path), cell, path))
        if not options:
            return None, None
        _, _, cell, path = min(options)
        return cell, path

    def _maybe_occupied(self):
        """Cells with a box or maybe a box (lost boxes, tags seen too few times to trust)."""
        occupied = {e.cell for e in self.estimates.values()}
        occupied |= self._lost_cells()
        for tag in TAGS.values():
            e = box_estimator.estimate(self._detections, tag, self._round_since)
            if e is not None:
                occupied.add(e.cell)
        return occupied

    def _clear_the_way(self):
        """L5 only: block still missing, so push the obstacle to open up unseen cells.

        In L5 the obstacle sits in the only corridor to the middle row and the block
        can't be seen from below it. Returns True if a push was queued.
        """
        if self.exit is None or self._missing() != ["block"]:
            return False
        here, box = self.robot_cell, self.estimates["obstacle"].cell
        cells = {(c, r) for c in range(maze.SIZE) for r in range(maze.SIZE)}
        occupied = self._maybe_occupied()
        reach_now = {c for c in cells if planner.walk_path(here, c, {box}) is not None}
        options = []
        for d, (dc, dr) in maze.DIRECTIONS.items():
            stand = (box[0] - dc, box[1] - dr)
            beyond = maze.neighbor(box, d)
            if not maze.inside(stand) or maze.blocked(stand, d) or maze.blocked(box, d) or beyond in occupied:
                continue
            path = planner.walk_path(here, stand, (cells - self._safe) | occupied)  # safe cells only
            if path is None:
                continue
            reach_after = {c for c in cells if planner.walk_path(box, c, {beyond}) is not None}
            if reach_after - reach_now:
                options.append((len(path), d, path))
        if not options:
            return False
        _, d, path = min(options)
        self._event(f"the obstacle blocks the way to cells we haven't seen; pushing it {d} out of the way")
        self.state = "DRIVE_TO_PUSH"
        self._queue_go_to_cell_center()
        self._queue_walk(path)
        self._queue_look_then_push(planner.Move("push", d, "obstacle"))
        return True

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
        delivered = block.cell == maze.TARGET
        if delivered and self.exit is None:
            # already in the target cell; leftover error is sideways or in the estimate, which a push can't fix
            self._finish("DONE", self._target_text())
            return
        if not delivered and self.pushes >= settings.MAX_PUSHES:
            self._fail("too many pushes")
            return
        obstacle = self.estimates.get("obstacle")
        cells = [block.cell] + ([obstacle.cell] if obstacle else [])
        if self.robot_cell in cells:
            self._fail(f"a box estimate is on the robot's own cell {self.robot_cell}")
            return
        self.plan_start = self.robot_cell
        self.plan = planner.plan(self.robot_cell, block.cell, obstacle.cell if obstacle else None, exit=self.exit)
        if self.plan is None:
            if delivered:
                self._fail("the block is on the target, but a box blocks the way out")
            else:
                self._finish("UNSOLVABLE", "no sequence of pushes can get the block to the target"
                             + (" and the robot out" if self.exit else ""))
            return
        if delivered and all(move.kind == "walk" for move in self.plan):
            # L5: block delivered, walk out
            self._event(f"leaving the maze: {planner.describe(self.plan)}")
            self.state = "LEAVE"
            self._queue_go_to_cell_center()
            self._queue_walk([move.direction for move in self.plan])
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
            self._queue_push(push)  # the check just measured the box from here
        else:
            self._queue_go_to_cell_center()
            self._queue_walk(walks)
            self._queue_look_then_push(push)

    def _queue_go_to_cell_center(self):
        """Drive to the center of robot_cell (the robot may have backed up out of it)."""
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
        """One turn and one straight drive per run of same-direction steps."""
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
        """Face the push direction, re-measure the box while still, then push.

        Measuring from the push spot means the robot and box share the same AMCL error.
        It doesn't turn again after the look, since that turn's AMCL update would land
        between the look and the push.
        """
        self._queue_turn(maze.HEADINGS[move.direction])
        self._steps.append((1.0, lambda: Do(lambda: setattr(self, "_look_since", self.time))))
        self._queue_wait(settings.LOOK_TIME)
        self._steps.append((1.0, lambda: Do(lambda: self._push_after_look(move))))

    def _push_after_look(self, move):
        """Use the new estimate if it's in the planned cell, otherwise keep the old one."""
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
        """Push a box one cell along a line through its measured center.

        The line aims at the next cell's center, clamped to MAX_PUSH_TILT_DEG off the
        grid since the 2 in box spins away if hit at a steep angle.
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
        self._queue_back_up(back, maze.HEADINGS[push["dir"]])  # stay square with the corridor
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
                self._queue_back_up(settings.RECOVER_BACKUP, maze.HEADINGS[push["dir"]])
                self._queue_wait(settings.LOOK_TIME)
                return
            if maze.cell_of(*self.grid_pose()[:2]) == push["to"]:
                # still in the box's cell after backing up, so the box is probably right in front
                # and too close to see. Turning or searching from here would hit it.
                self._fail(f"couldn't back away from the {name}: it's probably right in front of the robot")
                return
            if self._extra_backups == 2:
                # last try: face the cell it should be in and look twice as long
                self._extra_backups += 1
                self._event(f"still can't see the {name}; facing the cell it should be in and looking longer")
                tx, ty = maze.cell_center(push["to"])
                g = self.grid_pose()
                self._queue_turn(math.atan2(ty - g.y, tx - g.x))
                self._queue_wait(2 * settings.LOOK_TIME)
                return
            self._event(f"lost the {name}; searching")
            self.estimates.pop(name, None)
            # probably in one of these two; the search won't walk into them
            self._lost_at[name] = {push["from"], push["to"]}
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
            # on the target counts as done even if the block is rotated
            if expected == maze.TARGET and needs_topup:
                self._queue_topup()
                return
            if self.exit is not None:
                self._event(f"the block is on the target: {self._target_text()}")
                self.state = "PLAN"
                self._plan_next()  # plans the walk out of the maze
                return
            self._finish("DONE", self._target_text())
            return
        if name == "block":
            # a rotated block should square up on its next push; fail if it doesn't
            if turned and self._block_turned:
                self._fail(f"the block stayed turned {math.degrees(fresh.psi):.0f} degrees")
                return
            self._block_turned = turned

        if fresh.cell == push["from"] and self._topups < settings.MAX_TOPUPS:
            # moved less than half a cell; top up toward the same cell center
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
        if "block" not in self.estimates:  # L5's first push, before the block has been seen
            return True
        obstacle = self.estimates.get("obstacle")
        moves = planner.plan(self.robot_cell, self.estimates["block"].cell, obstacle.cell if obstacle else None,
                             exit=self.exit)
        nxt = next((m for m in moves or [] if m.kind == "push"), None)
        return nxt is None or nxt.direction != self._push["dir"] or nxt.box != self._push["box"]

    def _queue_topup(self):
        self._event(f"the {self._push['box']} stopped short; topping up")
        self._queue_push(planner.Move("push", self._push["dir"], self._push["box"]), topup=True)

    # ---- Problems ----

    def _timed_out(self):
        self._went_wrong("push took too long" if self.state == "PUSH" else f"move took too long in {self.state}")

    def _went_wrong(self, what):
        """Stop the current move, then check the box (if pushing) or back up and replan.

        Fails the run after MAX_TIMEOUTS of these.
        """
        self._steps.clear()
        self._motion = None
        self.corrections += 1
        self._timeouts += 1
        self._last_push_dir = None  # may be off the push line now
        if self._timeouts >= settings.MAX_TIMEOUTS:
            self._fail(f"{self._timeouts} moves took too long or went wrong; the robot may be stuck")
            return
        if self.state == "PUSH":
            self._event(f"{what}; checking the box")
            self._start_check()
        else:
            self._event(f"{what}; backing up and replanning")
            self.state = "RECOVER"
            self._queue_back_up(settings.RECOVER_BACKUP)

    def _step_away_from_wall(self):
        """Steps that move UNSTICK_STEP forward or back, away from the nearest maze wall."""
        g = self.grid_pose()
        c, s = math.cos(g.theta), math.sin(g.theta)
        ahead, _ = min(((c * (x - g.x) + s * (y - g.y), math.hypot(x - g.x, y - g.y)) for x, y in maze.WALL_POINTS),
                       key=lambda pair: pair[1])
        if ahead > 0:
            return [(settings.UNSTICK_STEP / settings.BACKUP_SPEED * 2 + 3.0,
                     lambda: BackUp(self.odom, settings.UNSTICK_STEP, self._wall_behind))]
        def make():
            p = self.grid_pose()
            end = (p.x + settings.UNSTICK_STEP * math.cos(p.theta), p.y + settings.UNSTICK_STEP * math.sin(p.theta))
            return Straight(self._to_odom((p.x, p.y)), self._to_odom(end), settings.WALK_SPEED)
        return [(settings.UNSTICK_STEP / settings.WALK_SPEED * 2 + 3.0, make)]

    def _driving_into_a_box_cell(self):
        """Stop a drive (not a push) that enters a cell where a box is or should be.

        The planner avoids those cells, but a stuck turn or bad AMCL pose can still
        send a drive into one, and once the robot is past a box it can't get back.
        """
        if not isinstance(self._motion, Straight) or self.state == "PUSH":
            return False
        cell = maze.cell_of(*self.grid_pose()[:2])
        if cell == self._motion_cell or cell not in self._box_cells():
            return False
        self._went_wrong(f"was about to drive into cell {cell}, where a box is or should be")
        return True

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
        """Grid -> odom transform from the current odom and AMCL poses."""
        return compose(self.odom, invert(self.grid_pose()))

    def _to_odom(self, point):
        p = compose(self._odom_from_grid(), Pose(point[0], point[1], 0.0))
        return p.x, p.y

    def _queue_turn(self, grid_heading):
        """Turn in place, then hold still so AMCL can update from a clean scan.

        Scans during the turn are smeared and AMCL won't update again until the robot moves.
        """
        self._steps += self._turn_steps(grid_heading)

    def _turn_steps(self, grid_heading, tries=0):
        """Turn, wait for the still scan, then check the heading."""
        def make():
            offset = self.odom.theta - self.grid_pose().theta
            return Turn(wrap(grid_heading + offset))
        return [(math.pi / settings.TURN_RATE + 5.0, make),
                (1.0, lambda: Do(lambda: setattr(self, "want_still_scan", True))),
                (settings.STILL_SCAN_TIME + 1.0, lambda: Wait(settings.STILL_SCAN_TIME)),
                (1.0, lambda: Do(lambda: self._check_turn(grid_heading, tries)))]

    def _check_turn(self, grid_heading, tries):
        """Check the heading with AMCL; if it's off, step away from the wall and turn again.

        If the back scrapes a wall the wheels keep spinning, so odometry reports a full turn anyway.
        """
        off = math.degrees(wrap(grid_heading - self.grid_pose().theta))
        if abs(off) <= settings.TURN_CHECK_DEG:
            return
        if tries < settings.TURN_RETRIES:
            self._event(f"the turn ended {abs(off):.0f} degrees off (stuck on a wall?); "
                        f"stepping away from the wall and turning again")
            self._steps[0:0] = self._step_away_from_wall() + self._turn_steps(grid_heading, tries + 1)
        else:
            self._went_wrong(f"the turn ended {abs(off):.0f} degrees off {tries + 1} times")

    def _queue_straight(self, start, end, speed):
        """start() gives the grid-frame start point, called when the move begins."""
        def make():
            s = start()
            return Straight(self._to_odom(s), self._to_odom(end), speed)
        length_guess = 2.0
        self._steps.append((length_guess / speed + 5.0, make))

    def _queue_back_up(self, distance, grid_heading=None):
        """Back up, holding grid_heading if given (else the starting heading)."""
        def make():
            heading = None if grid_heading is None else wrap(grid_heading + self.odom.theta - self.grid_pose().theta)
            return BackUp(self.odom, distance, self._wall_behind, heading)
        self._steps.append((distance / settings.BACKUP_SPEED * 2 + 3.0, make))

    def _wall_behind(self):
        """True if a wall is within WALL_STOP of the robot's back.

        Uses the nearer of the LiDAR gap and the maze walls moved into base_link with the
        AMCL pose, since the LDS-02 can't see closer than 16 cm (backed into a wall on 12/5).
        """
        g = self.grid_pose()
        c, s = math.cos(g.theta), math.sin(g.theta)
        # AMCL can be a few cm off sideways, so only count walls near the middle of the back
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

    def _lost_cells(self):
        """Cells where a missing box should be."""
        return {cell for name, cells in self._lost_at.items() if name in self._missing() for cell in cells}

    def _box_cells(self):
        """Cells where a box is or should be."""
        return {e.cell for e in self.estimates.values()} | self._lost_cells()

    def _missing(self):
        return [n for n in self.needed if n not in self.estimates]

    def _target_error(self):
        b = self.estimates["block"]
        tx, ty = maze.cell_center(maze.TARGET)
        return math.hypot(b.x - tx, b.y - ty)

    def _target_text(self):
        error = self._target_error()
        note = " (over 5 cm by our estimate; measure it with a ruler)" if error > settings.DONE_TOLERANCE else ""
        return f"block is {100 * error:.1f} cm from the target center{note}"

    def _event(self, text):
        self.events.append((round(self.time, 1), text))

    def summary(self):
        return {"result": self.result, "pushes": self.pushes, "corrections": self.corrections,
                "time": round(self.time, 1), "reason": self.events[-1][1] if self.events else ""}
