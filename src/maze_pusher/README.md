# maze_pusher

Our main package. Only `mission_node.py`, `sim_node.py`, `launch_parts.py` and the launch files use ROS. Everything else is plain Python, so the same mission code runs on the robot, in the simulator and in the tests.

The maze is a 4x4 grid of 16 inch (40.64 cm) cells with one-cell-wide corridors, defined at the top of `maze.py`. The robot starts in cell (2,0) facing east, and the target is cell (1,0). There are two 2 inch boxes, the block and the obstacle, each with the same ArUco tag on all four sides (IDs 1 and 5, since the staff detector treats IDs 1-5 as 50 mm tags).

## How a run works

1. Find the boxes. The robot turns in place in 30 degree steps, only to headings that could show it something new, and stops at each one so the camera and AMCL get a clean look. Tag readings become box positions (half a box behind the tag), and `box_estimator.py` takes the median. If a box is still missing, it searches again from nearby cells it knows are empty. In L5 the obstacle hides the block, so the robot pushes the obstacle out of the corridor once and searches again.
2. Plan. `planner.py` runs A* over the robot's cell and both box cells. A walk costs 1 and a push costs 3. If there's no plan, the robot reports UNSOLVABLE without pushing.
3. Push one cell. The robot drives with the point-offset controller from Lab 8 (`motion.py`). Before a push that follows a walk or a turn, it stops and looks at the box again from the push spot. It pushes along the line from the box's measured center to the next cell's center, tilted at most 5 degrees from the grid. Pushes aim 2 cm short.
4. Check. It backs up, looks at the box again, and then keeps going, tops up a short push (at most two in a row), or replans from where the box really is. When the block reaches the target, the run ends DONE.
5. Leave (L5 only). The L5 goal also has the robot at the exit, so after the block is delivered it walks out through the gap in the top wall.

If a walk or turn takes too long, the robot backs up 10 cm and replans. Back-ups stop early if the LiDAR or the known walls show a wall within 12 cm behind the robot. After each turn the robot checks its heading with AMCL. If it's more than 8 degrees off, the robot steps 6 cm away from the nearest wall and turns again.

All the speeds, gains and thresholds are in `settings.py`. Where the grid sits on the map is `MAP_TO_GRID` in `maze.py`.

By default the robot localizes with AMCL on our saved map. `robot.launch.py` can also run slam_toolbox or Cartographer instead (`localization:=slam` or `localization:=cartographer`); then the mission places the grid where the robot starts. We used AMCL for all our runs.

## Files

| File | What it does |
| --- | --- |
| [settings.py](maze_pusher/settings.py) | Speeds, gains and thresholds. |
| [maze.py](maze_pusher/maze.py) | Cells, walls, target, exit, the layouts, and the map-to-grid offset. |
| [planner.py](maze_pusher/planner.py) | A* over (robot cell, block cell, obstacle cell). |
| [box_estimator.py](maze_pusher/box_estimator.py) | Tag detections to box center, rotation and cell. |
| [motion.py](maze_pusher/motion.py) | Turn in place, drive straight with the point-offset law, back up holding a heading. |
| [mission.py](maze_pusher/mission.py) | The state machine and the check after every push. |
| [frames.py](maze_pusher/frames.py) | Camera and tag rotations, from the camera frame to the map. |
| [geometry.py](maze_pusher/geometry.py) | 2D poses and angle wrapping. |
| [mission_node.py](maze_pusher/mission_node.py) | ROS node: TF, `/aruco_markers`, `/scan` and `/amcl_pose` in, `/cmd_vel` out, plus the CSV log and RViz markers. |
| [sim_node.py](maze_pusher/sim_node.py) | The simulator as a ROS node with the same topics and frames as the robot. |
| [sim/](maze_pusher/sim/) | The 2D simulator (`world.py`) and a helper that plays one whole run (`runner.py`). |
| [fill_map.py](maze_pusher/fill_map.py) | Draws the walls from `maze.py` into the scanned map where the scan missed them. |
| [make_map.py](maze_pusher/make_map.py) | Draws a map straight from `maze.py` (`map:=maze_drawn`). |
| [launch_parts.py](maze_pusher/launch_parts.py) | The camera's static transform, shared by both launch files. |
| [launch/](launch/) | `robot.launch.py` (tag detector, camera transform, AMCL and map) and `sim.launch.py`. |
| [config/amcl.yaml](config/amcl.yaml) | TurtleBot3's AMCL settings with our changes. |
| [maps/](maps/README.md) | The maze maps. |
| [test/](test/) | Tests for the planner, estimator, frames, motions, simulator and whole runs. |
