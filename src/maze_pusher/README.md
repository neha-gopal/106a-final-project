# maze_pusher: a tour of our code

Everything here follows the project plan (`docs/project_plan.pdf`). Section numbers below are the plan's. Only the two `*_node.py` files and the launch files use ROS, so you can run, test, and change everything else on any laptop.

## How one run works

The mission node runs a state machine 20 times a second. Each time, it gets the robot's odometry pose, its map pose from AMCL, and any new tag detections, and it answers with a forward speed and a turn rate for `/cmd_vel`.

At the start the robot waits for AMCL to settle, then turns in place in 45° steps to find the boxes. Once it knows which cell each box is in, the planner finds the cheapest sequence of walks and pushes. The robot drives to the cell behind the box, turns to face the push, and pushes the box one cell. Then it backs up, looks at the box again, and decides what to do next: carry on, top up a push that stopped short, replan because the box went somewhere else, or stop. It repeats until the block is on the target, or until it decides there is no plan or something went wrong.

## Files

| File | What it does | Plan section |
| --- | --- | --- |
| [settings.py](maze_pusher/settings.py) | Every number we measure or tune. Change numbers here, not in the code. | all |
| [maze.py](maze_pusher/maze.py) | The maze: cells, walls, target, the L1–L4 layouts, and the map-to-grid offset. | 4, 5 |
| [planner.py](maze_pusher/planner.py) | A* over (robot cell, block cell, obstacle cell). Walks cost 1, pushes cost 3. | 6 |
| [box_estimator.py](maze_pusher/box_estimator.py) | Tag detections to box center, rotation, and cell, using the median of fresh detections. | 5 |
| [motion.py](maze_pusher/motion.py) | Turn in place, drive straight with the point-offset law, back up holding the heading. | 5, 7 |
| [mission.py](maze_pusher/mission.py) | The state machine that runs the whole task, plus the after-push checks. | 7, 8 |
| [frames.py](maze_pusher/frames.py) | Camera and tag rotations: camera frame to map frame, flattened onto the floor. | 5 |
| [mission_node.py](maze_pusher/mission_node.py) | ROS wrapper: TF and `/aruco_markers` in, `/cmd_vel` out, CSV log, RViz markers. | 8 |
| [sim/world.py](maze_pusher/sim/world.py) | The 2D simulator: robot, boxes, pushing, odometry slip, AMCL error, tag detections. | |
| [geometry.py](maze_pusher/geometry.py) | Poses, composing and inverting them, and the shared `wrap` for angle errors. | 5, 7 |
| [sim_node.py](maze_pusher/sim_node.py) | ROS wrapper that makes the simulator look exactly like the robot on topics and TF. | |
| [make_map.py](maze_pusher/make_map.py) | Draws the maze map from `maze.py` (a backup for the Cartographer map). | 4 |
| [sim/runner.py](maze_pusher/sim/runner.py) | Plays one whole run of the mission against the simulator (used by the tests and `sim/`). | 9 |
| [launch/](launch/) | `robot.launch.py` for the TurtleBot and `sim.launch.py` for the simulator. | |
| [launch_parts.py](maze_pusher/launch_parts.py) | The camera transform node that both launch files share. | 5 |
| [maps/](maps/README.md) | Where the Session 1 map goes. | 4 |
| [test/](test/) | The tests: planner, estimator, frames, motion, simulator, and whole runs. | 9 |

## The ideas worth explaining in the presentation

**Point-offset control (motion.py).** We track a point p a distance l ahead of `base_link`. Its velocity is A(θ)[v, ω], and A can be inverted, so choosing [v, ω] = A⁻¹(ṗ_d + k(p_d − p)) makes the error shrink like e^(−kt). With k = 1.5 per second, an error halves in about 0.46 s. Moves are planned in the map frame but tracked in the odom frame, converted once at the start of each move, so AMCL's small jumps never jerk the controller.

**Planning pushes (planner.py).** The state is the robot's cell plus both boxes' cells, not just the robot's position. That is why the planner can walk the robot around a box to push it from another side, or shove the obstacle out of the way first. The heuristic (push cost × the block's distance to the target) never overestimates, so A* finds the cheapest plan or proves there is none.

**Never trusting contact (mission.py).** A box can't be seen while it is being pushed. So each push moves it one cell only, then the robot backs up and measures it again, using only detections from after the back-up started. Every surprise becomes a re-measure and a replan, never a guess.

## Testing

```bash
pip install pytest numpy matplotlib
python3 -m pytest src/maze_pusher/test
```

The tests cover the plan's whole Section 9 table: the planner's push counts, and full simulated runs of L1, L2, L3, L4, and the nudge test. Run them before every pull request.
