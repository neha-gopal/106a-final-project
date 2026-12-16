# Simulator

A 2D simulator of the TurtleBot3 Burger in our maze. It runs the same `mission.py` the robot runs, so we could test the whole mission on a laptop without booking the robot.

![our mission code solving L3 in the simulator](demo.gif)

## Run it

You need numpy and matplotlib (`pip install -r sim/requirements.txt`). Run these from the top of the repo.

```bash
python3 sim/run_mission.py L3
```

Shows one whole run: finding the boxes, planning, pushing, checking and topping up. The layouts are `L1`, `L3`, `L4` and `L5`. Use `--seed 4` for different noise, `--no-window` to only print the result, or `--gif out.gif` to save an animation.

```bash
python3 sim/evaluate.py
```

Runs every layout 10 times and prints a results table. `--sweep` reruns it with all the noise multiplied by 1.5, 2 and 3, `--noise 2` runs the same table with all the noise doubled, `--placements` tries all 64 ways to put one or two boxes in the left half of the maze, and `--csv runs.csv` saves every run.

```bash
python3 sim/teleop.py L1
```

Drive the robot yourself with the `turtlebot3_teleop` keys: `w`/`x` speed, `a`/`d` turn, `s` stop. Click the window first.

On a lab computer, the simulator also runs as a ROS node with the same topics and TF frames as the robot:

```bash
ros2 launch maze_pusher sim.launch.py layout:=L1
ros2 run maze_pusher mission --ros-args -p layout:=L1    # in a second terminal
```

## What it models

The robot has the Burger's top speed (0.22 m/s), limited acceleration, and a body that can't go through walls. Boxes are 2 inch squares with a tag on every side. If the robot pushes near the middle of a face, the box goes straight. If it pushes farther off-center, the box spins. Boxes can't go through walls or each other.

Odometry over-counts by 3% while pushing and keeps counting if the robot is stuck. The AMCL pose is the true pose plus about 1.5 cm of slowly drifting error. Tags are seen 10 times a second with noise, only between 15 cm and 1 m from the camera, inside a 60 degree view, when nothing blocks them and the robot isn't turning fast. Box positions use the AMCL pose, so they carry its error like on the robot.

Its LiDAR only sees the walls (it sits above the boxes) and has no noise. It doesn't model the camera image, the battery or network delay. Errors that shift every reading the same way, like a wrong camera position, also won't show up here. Our guesses about the real world are the capitalized constants at the top of [world.py](../src/maze_pusher/maze_pusher/sim/world.py); everything we tune is in [settings.py](../src/maze_pusher/maze_pusher/settings.py) and is shared with the robot.

## Files

The simulator itself lives in `src/maze_pusher/maze_pusher/sim/` so the ROS node and these scripts can share it.

| File | What it does |
| --- | --- |
| [run_mission.py](run_mission.py) | Watch one run, or save it as a GIF. |
| [evaluate.py](evaluate.py) | Run every layout many times and print the results. |
| [teleop.py](teleop.py) | Drive with the keyboard. |
| [viewer.py](viewer.py) | Draws the world and what the mission believes (dashed boxes, dotted plan). |
| [setup_path.py](setup_path.py) | Lets these scripts import our package without building ROS. |
| [demo.gif](demo.gif) | Made with `python3 sim/run_mission.py L3 --gif sim/demo.gif`. |
