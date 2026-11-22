# Maze Pusher: C106A Final Project (Fall 2026)

A TurtleBot pushes boxes through a small cardboard maze until the main box sits on a taped target. The robot can only push, never pull. Our own code plans the pushes, drives each push, and finds the boxes from their ArUco tags. The full plan is in [docs/project_plan.pdf](docs/project_plan.pdf).

Team (GitHub names): GarySUppal, neha-gopal, epayopay-dev.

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

The whole repo is a ROS 2 workspace. The packages live in `src/`, and you run `colcon build` from the top folder. You don't need ROS for the plain Python parts, like the planner. You can test those on any laptop with `python3 -m pytest src/maze_pusher/test`.

No robot handy? The [simulator](sim/README.md) runs on any laptop with Python. Try driving the TurtleBot through the maze yourself:

```bash
python3 sim/teleop.py L2
```

## What's where

| Folder | What's in it |
| --- | --- |
| [docs/](docs/) | The project plan (read the `.pdf`, edit the `.tex`) and the course guidelines. |
| [src/maze_pusher/](src/maze_pusher/) | **Our own code:** planner, box estimator, push controller, state machine, logging. |
| [src/plannedcntrl/](src/plannedcntrl/) | Our Lab 8 point-offset controller. We reuse it as the inner loop for drives. |
| [src/turtlebot_controller/](src/turtlebot_controller/) | Our Lab 4 launch files: `tag_launch.py` (camera transform and tag detector) and `slam_launch.py` (making the map). |
| [src/ros2_aruco/](src/ros2_aruco/) | The staff ArUco tag detector from Lab 4. We don't edit it. |
| [sim/](sim/README.md) | A 2D TurtleBot simulator of our maze: pushing, odometry slip, AMCL error, tag detections. No ROS needed. |
| [hardware/](hardware/) | Printable ArUco tags (50 mm and 150 mm) and the camera calibration checkerboard. |
| [results/](results/) | Run logs, push-error tables, and plots. Videos and rosbags go in the team Drive folder instead. |

## Who owns what

Each role from the plan owns one part of the code. The file names are suggestions; the owner can change them. Fill in the owner column through a pull request once the team decides.

| Role | Owns | Suggested file in `src/maze_pusher/maze_pusher/` | Owner |
| --- | --- | --- | --- |
| Perception | Camera transform, tags, box center and cell, searching for boxes, grid alignment | `box_estimator.py` | |
| Planner | A* over box positions, spotting unsolvable layouts, replanning, planner tests, RViz plan markers | `planner.py` | |
| Motion | Turns, drives, pushes, back-ups, gains, top-up pushes | `push_controller.py` | |
| Integration | State machine, launch files, maze build, map, AMCL, robot booking | `state_machine.py` | |
| Evaluation and story | Logging, plots, videos, slides, website | `logger.py` and `results/` | |

Tests go in `src/maze_pusher/test/`. The planner test is simple: for each maze layout in the plan, the planner must find exactly the push count the plan lists.

## Key dates

| When | What |
| --- | --- |
| Week of 11/30 | Check-In 2: video of the furthest layout working, planner test results, push-test numbers. |
| Wed 12/2 | Midterm III. |
| By Wed 12/9 | Ten logged runs per layout with the final code, final uncut videos, slides. |
| Thu 12/10 – Fri 12/11 | Presentation: 10 minutes plus 3 minutes of questions. |
| Fri 12/18 | Website with videos and results. |

Robot booking: a team may hold at most 3 future hours. Going over costs the whole team a letter grade, so only one person books.
