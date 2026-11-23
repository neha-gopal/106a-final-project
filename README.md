# Maze Pusher: C106A Final Project (Fall 2026)

A TurtleBot pushes boxes through a small cardboard maze until the main box sits on a taped target. The robot can only push, never pull. Our own code plans the pushes, drives each push, and finds the boxes from their ArUco tags. The full plan is in [docs/project_plan.pdf](docs/project_plan.pdf).

Team (GitHub names): GarySUppal, neha-gopal, epayopay-dev, anchita-ganesh.

## Where we are (11/23)

The code for every part is written, and the whole mission runs in the simulator. All 37 tests pass, and `sim/evaluate.py` beats every bar in the plan's test table. Two stretch-tier items already work in the simulator: L5, where the obstacle must first be cleared out of the target, and boxes placed anywhere in the bottom room or corridor, even when one hides the other. Start with the [code tour](src/maze_pusher/README.md); it says which files you need to know line by line and which you can skip. The ROS side has been built and run under ROS 2 Humble against the simulator node, including the safeguards in the code tour, but not yet on a lab computer or the real robot. So the next steps, in order, are:

1. On a lab computer, build and run `ros2 launch maze_pusher sim.launch.py layout:=L2 mission:=true`. Fix anything that breaks there first.
2. Pick an owner for each role below, and assign yourself the matching issue.
3. Book Session 1 and follow [docs/ROBOT_DAY.md](docs/ROBOT_DAY.md).

## Get started

1. Accept the GitHub invite from your email.
2. Read [HOW_WE_WORK.md](HOW_WE_WORK.md) before you change anything. It is one page.
3. Clone and build on a lab computer, inside the same `ros2` Distrobox you used in Lab 4. The SSH key you set up in Lab 4 works for this private repo once you've accepted the invite. Clone it next to your lab repo, not inside `~/ros_workspaces`:

```bash
distrobox enter ros2
cd ~
git clone git@github.com:GarySUppal/106a-final-project.git
cd ~/106a-final-project
colcon build --symlink-install
source install/setup.bash
```

The whole repo is a ROS 2 workspace. The packages live in `src/`, and you run `colcon build` from the top folder. In every new terminal, run `distrobox enter ros2`, then `cd ~/106a-final-project && source install/setup.bash`. Don't also source your Lab 4 workspace in the same terminal: both have `ros2_aruco` and `turtlebot_controller`, and ROS would pick one of them unpredictably.

The whole mission already runs without a robot. On any laptop with Python, watch it solve a layout in the [simulator](sim/README.md):

```bash
pip install -r sim/requirements.txt
python3 sim/run_mission.py L3
```

On a lab computer, run the same thing through ROS, exactly as it will run on the robot. The first line keeps the simulator's messages on this computer, so they can't reach a real robot on the same network:

```bash
export ROS_LOCALHOST_ONLY=1
ros2 launch maze_pusher sim.launch.py layout:=L3 mission:=true
```

When we have the robot, follow [docs/ROBOT_DAY.md](docs/ROBOT_DAY.md). For how the code works, start with the [code tour](src/maze_pusher/README.md).

## What's where

| Folder | What's in it |
| --- | --- |
| [docs/](docs/) | The project plan (read the `.pdf`, edit the `.tex`), the [robot day guide](docs/ROBOT_DAY.md), and the course guidelines. |
| [src/maze_pusher/](src/maze_pusher/README.md) | **Our own code:** planner, box estimator, motions, mission state machine, ROS nodes, launch files, and the simulator core. Every number we tune is in `settings.py`, except the map offset in `maze.py`. |
| [src/plannedcntrl/](src/plannedcntrl/) | Our Lab 8 point-offset controller, kept for reference. `motion.py` uses the same law. |
| [src/turtlebot_controller/](src/turtlebot_controller/) | Our Lab 4 launch files. We still use `slam_launch.py` to make the map. |
| [src/ros2_aruco/](src/ros2_aruco/) | The staff ArUco tag detector from Lab 4. We don't edit it. |
| [sim/](sim/README.md) | Laptop scripts that run our mission in the 2D simulator, evaluate it, or let you drive. No ROS needed. |
| [hardware/](hardware/) | Printable ArUco tags (50 mm and 150 mm) and the camera calibration checkerboard. |
| [.github/](.github/pull_request_template.md) | The pull request template GitHub fills in for you. |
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

## Schedule

This follows the plan's Timeline section. Each robot session is about 3 hours, and only one person books them.

| When | What | Done when |
| --- | --- | --- |
| Session 1 (aim: by Tue 11/24) | Build the maze, measure the camera, make the map, check grid alignment, 20 test pushes. | Saved map and measured numbers are in a pull request. |
| Session 2 | Drives and the estimator on the robot; L1 end to end. | L1 works. |
| Session 3 | L2 and L4; tune the gains. | Check-In 2 (week of 11/30): video of the furthest layout working, planner test results, push-test numbers. |
| Session 4 | L3 and the nudge test; L5 and volunteer placements if time allows. | All layouts work. |
| Wed 12/2 | Midterm III. | |
| Session 5 (by Wed 12/9) | Ten logged runs per layout with the final code, final uncut videos, slides. | Results table and videos. |
| Thu 12/10 – Fri 12/11 | Presentation: 10 minutes plus 3 minutes of questions. | |
| Fri 12/18 | Website with videos and results. | |

If Session 1 hasn't happened by Tue 11/24, switch to the plan's late plan right away. Merge Sessions 2 and 3, move the nudge test to the stretch tier, and keep Session 5 for evaluation no matter what.

Robot booking: a team may hold at most 3 future hours. Going over costs the whole team a letter grade, so only one person books.
