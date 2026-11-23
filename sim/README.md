# Simulator

A 2D simulator of our TurtleBot3 Burger in the sample maze. It runs our real mission code, the same code the robot runs, on any laptop with Python. No ROS and no robot booking needed.

![our mission code solving L3 in the simulator](demo.gif)

## Run it on a laptop

You need numpy and matplotlib (`pip install -r sim/requirements.txt`). Run these from the top folder of the repo.

```bash
python3 sim/run_mission.py L3
```

This watches the whole mission solve a layout: finding the boxes, planning, pushing, re-measuring, and topping up. The layouts are `L1`, `L2`, `L3`, `L4` from the plan's test table, and `L5`, the plan's stretch layout. Add `--nudge` (with L2) for the nudge test, `--seed 4` for different noise, or `--no-window` to just print what happened.

```bash
python3 sim/evaluate.py
```

This runs every row of the plan's test table 10 times and prints a results table like the one the plan asks for on the real robot.

```bash
python3 sim/evaluate.py --sweep
```

This shows how much worse the world can get before the mission breaks. It reruns the table with every noise number multiplied by 1.5, 2, and 3: wheel slip, odometry error, AMCL error, tag jitter, and how much a box twists while being pushed. `--noise 2` runs the normal table at one noise level. `--placements` tries all 100 ways to put the boxes in the bottom room and corridor, as a volunteer might. The results from 11/23 are in [results/2026-11-23_sim_noise_sweep.md](../results/2026-11-23_sim_noise_sweep.md).

```bash
python3 sim/teleop.py L2
```

This lets you drive the robot yourself with the same keys as `turtlebot3_teleop`: `w`/`x` speed, `a`/`d` turn, `s` stop. Click the window first.

## Run it with ROS (lab computers)

The simulator also runs as a ROS node that looks exactly like the robot. It publishes the same TF frames and the same `/aruco_markers` messages, and listens on `/cmd_vel`. So the real launch-and-run steps can be practiced with no robot:

```bash
export ROS_LOCALHOST_ONLY=1                               # in both terminals: keep this off the real robot
ros2 launch maze_pusher sim.launch.py layout:=L2
ros2 run maze_pusher mission --ros-args -p layout:=L2     # second terminal
```

Add `clock_offset:=20` to the launch line to pretend the robot's clock is 20 seconds off from the lab computer's. The mission should still work, because it times tag sightings by when they arrive.

On robot day, only the first line changes, to `ros2 launch maze_pusher robot.launch.py robot:=<robot name>`. Leave out `robot:=` if the camera publishes on plain `/image_raw`. See [docs/ROBOT_DAY.md](../docs/ROBOT_DAY.md).

## What it models

The robot drives like a Burger: top speed 0.22 m/s, limited acceleration, and a body that can't pass through walls. The camera mount sticks out ahead of the body. It hits walls but passes over the boxes, as the plan's low box design assumes.

Boxes are 20 cm squares with the same tag on all four sides. A box slides straight out of the robot's way. If the robot's flat front covers the middle of a face, the box squares up and goes straight. Push farther off-center than that and it spins. A box can't go through a wall or another box; if it's stuck, so is the robot.

Odometry counts what the wheels turned. While pushing, the wheels slip 3%, so odometry says the robot went farther than it did. If the robot is stuck, odometry keeps counting. The AMCL pose is the true pose plus an error of about 1.5 cm that drifts slowly. Tags are seen 10 times a second, with noise, only between 15 cm and 1 m from the camera, inside a 60° view, when not hidden behind a wall or box, and when the robot isn't turning fast. They are moved into the map frame using the AMCL pose, so a measured box position carries AMCL's error, just like on the robot.

It does not model the LiDAR, the camera image itself, heights, battery, or network delay. The numbers about the real world are guesses: they are the CAPITAL names at the top of [world.py](../src/maze_pusher/maze_pusher/sim/world.py). After Session 1, replace them with what we measured. Numbers we choose (speeds, gains, thresholds) live in [settings.py](../src/maze_pusher/maze_pusher/settings.py) and are shared with the robot.

## Files

The simulator's core is inside our ROS package (`src/maze_pusher/maze_pusher/sim/`), so the ROS node and these laptop scripts share it.

| File | What it does |
| --- | --- |
| [run_mission.py](run_mission.py) | Watch the mission run, or save it as a GIF. |
| [evaluate.py](evaluate.py) | Run the plan's test table many times and print the results, at normal or higher noise. |
| [teleop.py](teleop.py) | Drive with the keyboard. |
| [viewer.py](viewer.py) | Draws the world, plus what the mission believes (dashed boxes, dotted plan). |
| [setup_path.py](setup_path.py) | Lets these scripts find our code without building ROS. |
| [requirements.txt](requirements.txt) | The Python packages these scripts need. |
| [demo.gif](demo.gif) | The animation at the top of this page, made with `run_mission.py L3 --gif`. |
