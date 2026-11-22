# Simulator

A small 2D simulator of our TurtleBot3 Burger in the sample maze. It runs on any laptop with Python, with no ROS and no robot booking. Use it to try our planner, box estimator, and push controller before a robot session.

![example run](demo.gif)

## Run it

You only need numpy and matplotlib (`pip install -r sim/requirements.txt`). Run these from the top folder of the repo.

```bash
python3 sim/teleop.py L2
```

This lets you drive the robot yourself with the same keys as `turtlebot3_teleop`: `w`/`x` to speed up or slow down, `a`/`d` to turn, and `s` to stop. Click the window first. The layouts are `L1`, `L2`, `L3`, `L4` (from the plan's test table) and `empty`.

```bash
python3 sim/example_run.py
```

This pushes the block in L1 to the target with hard-coded moves. It shows how code talks to the simulator. Add `--no-window` to just print the result, or `--seed 3` to change the noise.

```bash
python3 sim/test_sim.py
```

This checks that the simulator still behaves sensibly. Run it after you change anything in `sim/`.

## What it models

The robot drives like a Burger: top speed 0.22 m/s, limited acceleration, and a body that can't pass through walls. The camera mount sticks out 11.5 cm ahead of `base_link`. It hits walls but passes over the boxes, as the plan's low box design assumes.

Boxes are 20 cm squares with one tag on each side. A box slides straight out of the robot's way. If the robot's flat front covers the middle of a face, the box squares up and goes straight. Push farther off-center than that and it spins. A box can't go through a wall or another box; if it's stuck, so is the robot.

Odometry counts what the wheels turned. While pushing, the wheels slip 3%, so odometry says the robot went farther than it did. If the robot is stuck against a wall, odometry keeps counting. The dashed outline in the window shows where odometry thinks the robot is.

The AMCL pose is the true pose plus an error of about 1.5 cm that drifts slowly. Tag detections are noisy, come 10 times a second, and are moved into the map frame using the AMCL pose, just like TF does in Lab 4. So a measured box position carries AMCL's error too. Tags are only seen between 15 cm and 1 m from the camera, inside a 60° view, when not hidden behind a wall or box, and when the robot isn't turning fast (the image blurs).

It does not model the LiDAR, the camera image itself, heights, battery, or network delay. Every number above is a guess. They are the CAPITAL names at the top of [world.py](world.py). After Session 1, replace them with what we measured.

## How our code talks to it

Each simulator call stands for a ROS topic, so the same logic can later run in a ROS node.

| In the simulator | On the real robot |
| --- | --- |
| `sim.cmd_vel(v, w)` | publish a `Twist` on `/cmd_vel` |
| `sim.odom()` | `/odom`, wheel odometry in the odom frame |
| `sim.amcl_pose()` | `/amcl_pose`, robot pose in the map frame |
| `sim.tag_detections()` | `/aruco_markers`, moved into the map frame with TF |
| `sim.step()` | time passing (one step is 0.02 s) |

`sim.robot`, `sim.boxes`, and `sim.block_error()` are the true positions. Use them only to grade a run or draw plots, never inside our robot code, because the real robot can't know them. `sim.place_box(...)` moves a box by hand, as in the plan's nudge test.

The easiest way to use the simulator is to write your part as plain Python functions or classes. For example, `planner.py` takes the maze and box cells and returns pushes, with no ROS inside. Then the simulator and the ROS node can both call the same code. [example_run.py](example_run.py) shows the loop: read sensors, decide, `cmd_vel`, `step`.

## Files

| File | What it does |
| --- | --- |
| [maze.py](maze.py) | The maze walls, the target, and the box layouts, copied from the plan. |
| [world.py](world.py) | The simulator: robot, boxes, pushing, and sensors. |
| [viewer.py](viewer.py) | Draws the world with matplotlib. |
| [teleop.py](teleop.py) | Drive with the keyboard. |
| [example_run.py](example_run.py) | A scripted L1 run that shows how to use the simulator. |
| [geometry.py](geometry.py) | Small geometry helpers (collisions, angles). |
| [test_sim.py](test_sim.py) | Checks for the simulator itself. |
