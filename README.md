# Maze Pusher: C106A Final Project (Fall 2026)

A TurtleBot pushes boxes through a small cardboard maze until the main box sits on a taped target. The robot can only push, never pull. Our own code plans the pushes, drives each push, and finds the boxes from their ArUco tags. The full plan is in [docs/project_plan.pdf](docs/project_plan.pdf).

Team (GitHub names): GarySUppal, neha-gopal, epayopay-dev, anchita-ganesh.

## Get started

1. Accept the GitHub invite from your email.
2. Read [HOW_WE_WORK.md](HOW_WE_WORK.md) before you change anything. It is one page.
3. Clone and build on a lab computer (or any computer with ROS 2):

```bash
git clone https://github.com/GarySUppal/106a-final-project.git
cd 106a-final-project
colcon build --symlink-install
source install/setup.bash
```

The whole repo is a ROS 2 workspace. The packages live in `src/`, and you run `colcon build` from the top folder.

The whole mission already runs without a robot. On any laptop with Python, watch it solve a layout in the [simulator](sim/README.md):

```bash
pip install -r sim/requirements.txt
python3 sim/run_mission.py L3
```

On a lab computer, run the same thing through ROS, exactly as it will run on the robot:

```bash
ros2 launch maze_pusher sim.launch.py layout:=L3 mission:=true
```

When we have the robot, follow [docs/ROBOT_DAY.md](docs/ROBOT_DAY.md). For how the code works, start with the [code tour](src/maze_pusher/README.md).

## What's where

| Folder | What's in it |
| --- | --- |
| [docs/](docs/) | The project plan (read the `.pdf`, edit the `.tex`), the [robot day guide](docs/ROBOT_DAY.md), and the course guidelines. |
| [src/maze_pusher/](src/maze_pusher/README.md) | **Our own code:** planner, box estimator, motions, mission state machine, ROS nodes, launch files, and the simulator core. Every number we tune is in `settings.py`. |
| [src/plannedcntrl/](src/plannedcntrl/) | Our Lab 8 point-offset controller, kept for reference. `motion.py` uses the same law. |
| [src/turtlebot_controller/](src/turtlebot_controller/) | Our Lab 4 launch files. We still use `slam_launch.py` to make the map. |
| [src/ros2_aruco/](src/ros2_aruco/) | The staff ArUco tag detector from Lab 4. We don't edit it. |
| [sim/](sim/README.md) | Laptop scripts that run our mission in the 2D simulator, evaluate it, or let you drive. No ROS needed. |
| [hardware/](hardware/) | Printable ArUco tags (50 mm and 150 mm) and the camera calibration checkerboard. |
| [results/](results/) | Run logs, push-error tables, and plots. Videos and rosbags go in the team Drive folder instead. |

## Who owns what

The code for every part exists and runs in the simulator. Each owner's job now is to understand their part well enough to present it, test it on the robot, and tune it. Fill in the owner column through a pull request.

| Role | Owns | Files in `src/maze_pusher/maze_pusher/` | Owner |
| --- | --- | --- | --- |
| Perception | Camera transform, tags, box center and cell, searching for boxes, grid alignment | `box_estimator.py`, `frames.py` | |
| Planner | A* over box positions, spotting unsolvable layouts, replanning, planner tests, RViz plan markers | `planner.py`, `maze.py` | |
| Motion | Turns, drives, pushes, back-ups, gains, top-up pushes | `motion.py` | |
| Integration | State machine, launch files, maze build, map, AMCL, robot booking | `mission.py`, `mission_node.py`, `launch/` | |
| Evaluation and story | Logging, plots, videos, slides, website | `sim/evaluate.py`, `results/` | |

Tests live in `src/maze_pusher/test/` and cover the plan's whole Section 9 table. Run them before every pull request: `python3 -m pytest src/maze_pusher/test`.

## Key dates

| When | What |
| --- | --- |
| Week of 11/30 | Check-In 2: video of the furthest layout working, planner test results, push-test numbers. |
| Wed 12/2 | Midterm III. |
| By Wed 12/9 | Ten logged runs per layout with the final code, final uncut videos, slides. |
| Thu 12/10 – Fri 12/11 | Presentation: 10 minutes plus 3 minutes of questions. |
| Fri 12/18 | Website with videos and results. |

Robot booking: a team may hold at most 3 future hours. Going over costs the whole team a letter grade, so only one person books.
