# Maze Pusher

Our EECS/ME C106A final project (Fall 2026, Team 8). A TurtleBot3 Burger pushes ArUco-tagged boxes through a small cardboard maze until the block sits on a target cell. The robot can only push, so it plans the pushes ahead of time with A* over the robot's cell and both box cells. It finds the boxes with its camera, and after every push it backs up and checks where the box really ended up.

Team: Gary Uppal, Neha Gopal, Anchita Ganesh, Erson Payopay.

## Build

The repo is a ROS 2 Humble workspace. On the lab computers we built it inside the same `ros2` Distrobox we used for the labs.

```bash
git clone https://github.com/GarySUppal/106a-final-project.git
cd 106a-final-project
colcon build --symlink-install
source install/setup.bash
```

Every new terminal needs `distrobox enter ros2`, then `cd 106a-final-project && source install/setup.bash`.

## Run on the robot

Bring up the TurtleBot and its camera the same way as in Lab 4. Put the robot on the cross in cell (2,0), facing east, and put the boxes in the cells listed for your layout in `LAYOUTS` in `src/maze_pusher/maze_pusher/maze.py`. Then:

```bash
ros2 launch maze_pusher robot.launch.py robot:=<robot name>
ros2 run maze_pusher mission --ros-args -p layout:=L5    # in a second terminal
```

Leave out `robot:=` if the camera publishes on plain `/image_raw`. The layouts are `L1` (one push), `L3` (obstacle in the way), `L4` (no solution) and `L5` (hidden block, then leave through the top gap). There's no L2, because with one-cell-wide corridors there was no room for the push, walk around, push again layout we first planned. Add `map:=maze_drawn` to the launch to use the map drawn from `maze.py` instead of the scanned one. Each run writes a CSV log to `~/maze_pusher_logs`.

## Run without the robot

The mission code is plain Python, so it also runs in our 2D simulator on any laptop:

```bash
pip install -r sim/requirements.txt
python3 sim/run_mission.py L3
python3 sim/evaluate.py
python3 -m pytest src/maze_pusher/test
```

On a lab computer you can run the same thing through ROS with `ros2 launch maze_pusher sim.launch.py layout:=L3 mission:=true`. See [sim/README.md](sim/README.md) for more.

## What's where

| Folder | What's in it |
| --- | --- |
| [src/maze_pusher/](src/maze_pusher/README.md) | Our package: planner, box estimator, motions, mission state machine, ROS nodes, launch files, AMCL settings, maps and tests. |
| [sim/](sim/README.md) | Laptop scripts that run the mission in the simulator, evaluate it, or let you drive. |
| [src/plannedcntrl/](src/plannedcntrl/) | Our Lab 8 point-offset controller, kept for reference. `motion.py` uses the same control law. |
| [src/turtlebot_controller/](src/turtlebot_controller/) | Our Lab 4 launch files. We made the maze map with `slam_launch.py`. |
| [src/ros2_aruco/](src/ros2_aruco/) | The staff ArUco tag detector from Lab 4, unchanged. |
| [hardware/](hardware/) | Printable ArUco tags (50 mm and 150 mm) and a camera calibration checkerboard. |
