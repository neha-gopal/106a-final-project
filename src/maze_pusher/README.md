# maze_pusher: a tour of our code

Everything here follows the project plan (`docs/project_plan.pdf`). Section numbers below are the plan's. Only the two `*_node.py` files and the launch files use ROS, so you can run, test, and change everything else on any laptop.

## The big idea

The robot is a careful pusher that never trusts its own pushes. It pushes a box one cell, backs off, looks at the box again, and only then decides what to do next. Everything else in this package supports that loop.

The maze is a 4×4 grid of 16 inch (40.64 cm) cells with one-cell-wide corridors, drawn at the top of `maze.py`. The robot always starts in the gap in the bottom wall, cell (2, 0), facing east. The target is cell (1, 0), in the bottom-left corner area, and the only way to push the block into it is south from (1, 1). In L5 the robot also has to leave at the end, through the gap in the top wall to the exit, (1, 4), just outside the maze above (1, 3). There are two 2 inch boxes, each with the same ArUco tag on all four sides. The **block** is the box we deliver, and the **obstacle** may be in the way.

## What talks to what in ROS

Four pieces run at the same time. Only the last one is our code.

```
camera ──image──▶ ArUco detector ──/aruco_markers──▶ ┐
LiDAR + saved map ──▶ AMCL ──TF map → odom────────▶ ├─▶ mission node ──/cmd_vel──▶ wheels
wheel encoders ─────────────TF odom → base_link────▶ ┘
```

The staff **tag detector** (`ros2_aruco`) finds tags in the camera image and reports where each one is relative to the camera. **AMCL** matches the LiDAR scan against the map we save in Session 1, which tells the robot where it is in the maze. AMCL is accurate, but it jumps a little now and then. Because it keeps correcting where the robot is, wheel odometry's drift never builds up. To compare, `robot.launch.py` can run SLAM instead (`localization:=slam` for slam_toolbox, or `cartographer`), which builds the map while the robot drives; the mission then places the grid where the robot starts (`maze.place_grid_at_start`). **Wheel odometry** gives a smooth, short-term sense of motion, but it drifts and over-counts when the wheels slip. A fixed transform from `launch_parts.py` says where the camera sits on the robot, so a tag seen by the camera can be placed on the map.

The **mission node** (`mission_node.py`, which wraps `mission.py`) runs 20 times a second. Each time, it reads where the robot is and any new tag sightings, and it sends back one forward speed and one turn rate on `/cmd_vel`. For the robot's map pose, it applies AMCL's newest map → odom correction to the newest odometry. Asking TF for map → base_link directly would hand back a correction about a second old, because AMCL stamps each correction one second ahead. On the robot, `robot.launch.py` starts the detector, the camera transform, and AMCL. In the simulator, `sim.launch.py` starts a fake robot that publishes the same topics, so the mission node can't tell the difference.

## How one run works

1. **Find the boxes.** The robot turns in place, in 30° steps, to the headings that can show it something new, pausing at each, because a moving camera blurs the tags. It skips a heading that faces a wall right next to it, or a corridor whose cells it already knows are empty. Each tag sighting becomes a box position: the tag's place on the map, plus half a box behind it. Taking the median of about 10 sightings removes the jitter (`box_estimator.py`). If one box hides the other, the robot searches again from nearby cells it knows are empty (the three rules below). In L5 the obstacle sits in the only corridor up to the middle row, and the block can't be seen from anywhere below it. So when L5 runs out of cells to look from, it pushes the obstacle one cell out of the way (north, into (2, 3)) and searches again (`_clear_the_way`). Only L5 does this, because that push lands in a cell the camera couldn't check.
2. **Plan.** A* searches over states made of the robot's cell *and* each box's cell, not just where the robot is. That's what lets it decide to walk around below the block before pushing it north, or to shove the obstacle aside first. A walk costs 1 and a push costs 3. If no plan exists, as in L4, where the block is stuck against the bottom wall, the robot says UNSOLVABLE without pushing anything (`planner.py`).
3. **Drive to the push spot and push one cell.** The robot turns only at cell centers, then drives straight with our Lab 8 point-offset controller. Each drive takes its goal from AMCL's pose when it starts, so after every turn the robot stands still for half a second and asks AMCL for one update from that still scan (`request_nomotion_update`). The scans taken while turning are smeared, which is also why turns are capped at 0.4 rad/s (`TURN_RATE`). That controller steers a point 10 cm ahead of the robot, which makes the path error shrink exponentially (`motion.py`). Each push drives along a line from the box's measured center toward the next cell's center, so a box sitting off its cross gets steered back. That line tilts at most 5° from the grid (`MAX_PUSH_TILT_DEG`), so the robot's flat front meets the small box nearly square; hit at a steep angle, it would spin. Before a push that follows a walk or a turn, the robot faces straight down the push, stands still for a second, and measures the box again (`_queue_look_then_push`). The box and the robot are then measured from the same spot with the same AMCL pose, so AMCL's drift on the way over cancels out of the push line, and a camera that's off in distance only shifts the box along the push, not sideways. Each push aims to leave the box 2 cm short of the cell center, because the robot can always push more but can never pull back.
4. **Back up and look again.** The camera can't see a box while touching it, so after every push the robot backs up and measures the box again. It uses only sightings from after the back-up started. Then it decides one of four things:
   - The box is where it should be: carry on with the plan.
   - The box stopped more than 3 cm short, or never left its cell: do a small top-up push (at most 2 in a row).
   - The box ended up in a different cell: throw the plan away and replan from what it sees.
   - The block is on the target within 5 cm: finish DONE. In L5, go on to step 5 instead.
5. **Leave (L5 only).** The planner's goal in L5 is the block on the target *and* the robot on the exit, so it never parks a box on the way out. (That's why L5 can't use L3's boxes: L3's obstacle can only go west into (0, 2), the one way out.) Once the block is on the target, the robot walks N W N E N from (1, 1) and out through the top gap, then finishes DONE (`LEAVE` state).

**When something goes wrong, the robot doesn't guess.** If a push takes too long, it stops and checks the box. If any other move takes too long, it backs up 10 cm and replans. Turns are checked too: odometry keeps counting when a turn is stuck on a wall, so after each turn the robot asks AMCL whether it really faces the right way, and if not, it steps 6 cm away from the nearest wall and turns again (`_check_turn`). A drive (not a push) may never enter a cell where a box is or should be (`_driving_into_a_box_cell`), so the robot can't end up past a box and trapped behind it. If three moves take too long or go wrong in one run, the robot is probably stuck, so the run ends as FAILED instead of retrying forever. After a push, the back-up holds the corridor's exact direction, not the push's (which can lean a few degrees), so it doesn't drift toward a side wall. If the box still can't be seen, the robot backs up a little more (twice), then faces the cell the box should be in and looks twice as long. Only then is the box lost, and the search won't walk into the cell it was pushed from or into. If the robot never got out of the cell the box went into, it stops instead of searching on top of the box. The camera faces forward, so a back-up is the one move the robot makes blind; the LiDAR watches behind it, and a back-up stops early if a wall is within 12 cm of the robot's back (`WALL_STOP`). The LiDAR can't see closer than 16 cm, so the mission also checks the maze's known walls from its AMCL pose and uses whichever wall is nearer. A lost box starts a new search, and after three search rounds the run ends as FAILED. A block that stays rotated more than 15° after the push meant to square it also ends the run as FAILED, unless it is already on the target: then the run finishes DONE however it sits. The ROS node also stops the robot whenever odometry or AMCL's correction stops updating, and carries on when they come back. Every run, finished or stopped, saves a CSV log for `results/`.

## The simulator versus the real robot

The same `mission.py` drives both. The simulator (`sim/world.py`) already models the errors we expect most. While pushing, the wheels slip 3%, so odometry says the robot went farther than it did, and odometry keeps counting if the robot is stuck. AMCL is about 1.5 cm off and drifts. Tag sightings jitter, and tags are only seen between `TAG_MIN_X` (26.5 cm from `base_link` until measured) and 1 m away, inside a 60° view, when nothing blocks them, and when the robot isn't turning fast. A box spins if it's pushed off-center, and the robot's body can't pass through walls.

Because the robot looks again after every push, random errors like these don't build up from one push to the next. The noise sweep (`results/`) shows the mission still works at about 1.5× these guesses.

What the simulator can't show us, from most to least risky:

1. **Errors that shift every measurement the same way.** Examples are a camera position that's 2 cm off, a map that's slightly rotated relative to the grid, or a maze built with cells that aren't really 16 inches. Looking again can't catch these, because every look is wrong in the same direction. The robot would report DONE while the box is really 5 cm off. Session 1 in `docs/ROBOT_DAY.md` exists to measure these.
2. **Real box physics.** Friction varies, a box can catch on floor tape, and cardboard walls move when bumped.
3. **AMCL in a small maze.** Real AMCL can jump or settle on the wrong pose, especially in a small maze that looks similar in several directions.
4. **The camera.** Autofocus blur, lighting, and motion blur.
5. **Plumbing.** Topic names, Wi-Fi delay, and the battery. (Tag sightings are timed by when they reach the lab computer, so the robot's clock doesn't matter.)

After Session 1, put the measured numbers into the CAPITAL constants at the top of `sim/world.py`. From then on, the simulator predicts the real robot instead of guessing.

## Files

| File | What it does | Plan section |
| --- | --- | --- |
| [settings.py](maze_pusher/settings.py) | Every number we measure or tune. Change numbers here, not in the code. | all |
| [maze.py](maze_pusher/maze.py) | The maze: cells, walls, target, exit, the L1–L5 layouts, and the map-to-grid offset. | 4, 5 |
| [planner.py](maze_pusher/planner.py) | A* over (robot cell, block cell, obstacle cell). Walks cost 1, pushes cost 3. In L5 the robot must also end on the exit. | 6 |
| [box_estimator.py](maze_pusher/box_estimator.py) | Tag detections to box center, rotation, and cell, using the median of fresh detections. | 5 |
| [motion.py](maze_pusher/motion.py) | Turn in place, drive straight with the point-offset law, back up holding the heading (stopping if the LiDAR sees a wall behind). | 5, 7 |
| [mission.py](maze_pusher/mission.py) | The state machine that runs the whole task, plus the after-push checks. | 7, 8 |
| [frames.py](maze_pusher/frames.py) | Camera and tag rotations: camera frame to map frame, flattened onto the floor. | 5 |
| [mission_node.py](maze_pusher/mission_node.py) | ROS wrapper: TF and `/aruco_markers` in, `/cmd_vel` out, CSV log, RViz markers. | 8 |
| [sim/world.py](maze_pusher/sim/world.py) | The 2D simulator: robot, boxes, pushing, odometry slip, AMCL error, tag detections. | |
| [geometry.py](maze_pusher/geometry.py) | Poses, composing and inverting them, and the shared `wrap` for angle errors. | 5, 7 |
| [sim_node.py](maze_pusher/sim_node.py) | ROS wrapper that makes the simulator look exactly like the robot on topics and TF. | |
| [make_map.py](maze_pusher/make_map.py) | Draws the maze map from `maze.py` (`map:=maze_drawn`), in the same frame as the 12/5 scan. | 4 |
| [fill_map.py](maze_pusher/fill_map.py) | Draws `maze.py`'s walls into the Cartographer map where the scan missed them, so AMCL has every wall to match. | 4 |
| [sim/runner.py](maze_pusher/sim/runner.py) | Plays one whole run of the mission against the simulator (used by the tests and `sim/`). | 9 |
| [launch/](launch/) | `robot.launch.py` for the TurtleBot and `sim.launch.py` for the simulator. | |
| [config/amcl.yaml](config/amcl.yaml) | Our AMCL settings: TurtleBot3's own, with the values we changed marked. | |
| [launch_parts.py](maze_pusher/launch_parts.py) | The camera transform node that both launch files share. | 5 |
| [maps/](maps/README.md) | The 12/5 scan (`maze`, the default) and the map drawn from `maze.py` (`maze_drawn`). | 4 |
| [test/](test/) | The tests: planner, estimator, frames, motion, simulator, and whole runs. | 9 |

## What you need to know, and what you can skip

You present this code, and the questions will test whether you understand it. You don't need every line, though. This is how deep each file goes.

| How well | Files | Why |
| --- | --- | --- |
| Every line | `planner.py`, `motion.py`, `box_estimator.py`, `maze.py`, `settings.py` | They're short (40–120 lines), and they hold the ideas below. Expect questions on them. |
| Every decision | `mission.py` | It's long because it queues up many small steps. Know the states, what the robot decides after each push, and the three search rules in `_next_lookout`. Skip the queueing helpers. |
| The idea only | `frames.py`, `geometry.py` | The camera-to-map rotation and small pose helpers. Know what goes in and what comes out (plan Section 5). |
| What it does | `mission_node.py`, `launch/`, `config/`, `launch_parts.py`, `make_map.py`, `fill_map.py` | The ROS wrapper: which topics go in and out, and what each launch file starts. The ROBOT_DAY guide covers what you need. |
| Skip | `sim/`, `sim_node.py`, the scripts in the top-level `sim/` folder | The simulator is a test tool, not part of the robot. Just know it exists, what it models, and that the same mission code runs in it. |

## The ideas worth explaining in the presentation

**Point-offset control (motion.py).** We track a point p a distance l ahead of `base_link`. Its velocity is A(θ)[v, ω], and A can be inverted, so choosing [v, ω] = A⁻¹(ṗ_d + k(p_d − p)) makes the error shrink like e^(−kt). With k = 1.5 per second, an error halves in about 0.46 s. Moves are planned in the map frame but tracked in the odom frame, converted once at the start of each move, so AMCL's small jumps never jerk the controller.

**Planning pushes (planner.py).** The state is the robot's cell plus both boxes' cells, not just the robot's position. That is why the planner can walk the robot around a box to push it from another side, or shove the obstacle out of the way first. The heuristic (push cost × the block's distance to the target) never overestimates, so A* finds the cheapest plan or proves there is none.

**Never trusting contact (mission.py).** A box can't be seen while it is being pushed. So each push moves it one cell only, then the robot backs up and measures it again, using only detections from after the back-up started. Every surprise becomes a re-measure and a replan, never a guess.

**Finding a hidden box (mission.py, `_next_lookout`).** One box can hide the other. For example, along the middle row the obstacle at (1, 2) hides a block at (0, 2). Driving over to look is risky, because the robot might drive into the hidden box and shove it without knowing. So the search works like walking through a dark room, using three rules. First, after turning in place without seeing the box, the open cells right next to the robot must be empty, because a box that close would have been seen. Those cells are safe, with two exceptions: a cell where a tag was seen even once during this search, too few times to trust, and the cell a lost box was pushed into just before it went missing, since it's probably still there. (If `TAG_MIN_X` says the camera can't read a tag in the next cell, no cell counts as safe, and the robot stops and says to tilt the camera down.) Second, the robot walks only through safe cells. Third, it looks again from the safe cell closest to where the search started, so it searches outward in rings, at most `MAX_LOOKOUTS` times. In the 4×4 maze a hidden box often can't be seen from any other cell, so the robot then stops with FAILED. Either way, it never touches a box it hasn't seen. The old version looked from two fixed cells and shoved the hidden box.

## Testing

```bash
pip install pytest numpy matplotlib
python3 -m pytest src/maze_pusher/test
```

The tests cover the test table: the planner's push counts, and full simulated runs of L1, L3, L4, and L5. The old L2 and nudge tests are gone, because the 4×4 maze has no room for them. (L5 is new: the old one, clearing the obstacle out of the target, doesn't fit either.) Run them before every pull request.
