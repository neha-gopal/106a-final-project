# Robot day guide

Robot time is short (3 future hours per team), so do everything you can before the session, and follow these steps in order once you have the robot. Every command runs from the top folder of the repo on a lab computer, after `colcon build --symlink-install` and `source install/setup.bash`. With `--symlink-install`, edits to Python files such as `settings.py` and `maze.py` take effect when you restart the node, without a rebuild. New map files still need a rebuild.

## Before the session

1. Pull `main` and build on a lab computer. Then check that the whole system runs there against the simulator, with no robot. The first line keeps the simulator's messages on this computer. Without it, a powered robot on the same network could receive the simulator's drive commands.

   ```bash
   export ROS_LOCALHOST_ONLY=1
   ros2 launch maze_pusher sim.launch.py layout:=L2 mission:=true
   ```

   Open a new terminal (or run `unset ROS_LOCALHOST_ONLY`) before working with the real robot.

   The mission should print its plan and finish with `DONE` after about 90 seconds. If it doesn't, fix that first. It is much cheaper than finding it on robot time.

2. Build the maze to the plan's measurements: 40 cm cells, walls at least 25 cm tall, and every wall position marked with floor tape. Mark each cell center with a small cross of tape. You will place boxes and the robot on these crosses.

3. Print the tags. Each box carries the **same tag ID on all four sides**. The staff tag detector ignores `marker_size` for IDs 1 to 11: it always treats IDs 1–5 and 11 as 50 mm tags, and IDs 6–10 as 150 mm tags. So use one of these two pairs, and set `BLOCK_TAG` and `OBSTACLE_TAG` in `src/maze_pusher/maze_pusher/settings.py` to match.

   | Tag size | Block | Obstacle |
   | --- | --- | --- |
   | 50 mm (low box) | ID 1, four copies | ID 5, four copies |
   | 150 mm (tall box) | ID 6, four copies | ID 7, four copies |

   The files are in `hardware/aruco_tags/`. Print on white paper, leave a white border about one tag-square wide, and center a tag on each side of the box.

## Session 1: measure, map, and test pushes

**Safety first.** If the Wi-Fi link drops, the robot keeps driving its last command, and nothing on the lab computer can stop it. Our speeds are slow (0.15 m/s at most), but someone should always be ready to pick the robot up or flip its power switch. Close any `teleop_keyboard` before starting the mission. Teleop keeps sending its own commands even when no key is pressed, and the two fight.

Start the robot the same way as in Lab 4: power it on, `ping <robot name>`, then `ssh <robot name>@<robot name>` (the password is in Lab 4). In that ssh terminal run `ros2 launch turtlebot3_bringup robot.launch.py`, and in a second ssh terminal run `ros2 launch usb_cam usb_cam.launch.py`. Our launch file replaces Lab 4's `tag_launch.py`, so don't run that one.

On the lab computer, run `ros2 topic list | grep image_raw`. If you see `/<robot name>/image_raw`, pass `robot:=<robot name>` to every `robot.launch.py` command below. If you see just `/image_raw`, leave `robot:=` out.

**1. Measure the camera.** With a ruler, measure how far the camera lens is ahead of `base_link` (the point midway between the wheels), how high it is above `base_link` (which sits about 1 cm above the floor), and how far it tilts down. Put the three numbers in `settings.py` (`CAMERA_X`, `CAMERA_Z`, `CAMERA_TILT_DEG`), then restart the launch file. Both launch files read them from there.

**2. Check the camera transform.** Start the camera and the tag detector without localization:

```bash
ros2 launch maze_pusher robot.launch.py robot:=<robot name> localization:=false
```

In a second terminal, hold a box in front of the robot and compare the tag's distance with a tape measure at 30, 50, and 100 cm:

```bash
ros2 run tf2_ros tf2_echo base_link ar_marker_1
```

The `x` value is measured from `base_link` (midway between the wheels), not from the lens, so measure the tape from there too. It should match to within a centimeter or two. If every distance is off by about 3 times, the tag ID and tag size don't match (see the table above). If every distance is off by some other constant factor, the camera's calibration file is probably a generic one. Calibrate it with ROS's `camera_calibration` package and the checkerboard in `hardware/`. If the image blurs while the camera refocuses, turn autofocus off with `v4l2-ctl`, as the plan says. While you're here, note the closest and farthest distances where the tag still reads. When you're done, stop this launch (Ctrl-C) before step 4. Otherwise two tag detectors run, and every sighting counts twice.

**3. Make the map.** Take both boxes out. Put the robot on the center of cell (0,0) facing east. Start mapping with Lab 4's launch file and drive slowly through every room and the corridor:

```bash
ros2 launch turtlebot_controller slam_launch.py
```

Then save the map into our package and stop Cartographer (Ctrl-C). Cartographer and AMCL must never run together, because both publish the map to odom transform.

```bash
ros2 run nav2_map_server map_saver_cli -f src/maze_pusher/maps/maze
colcon build --symlink-install --packages-select maze_pusher
```

If mapping goes badly and the maze was built exactly to the plan's measurements, a drawn map is a backup. It lines up with the grid perfectly:

```bash
ros2 run maze_pusher make_map src/maze_pusher/maps/maze
colcon build --symlink-install --packages-select maze_pusher
```

Either way, rebuild after saving the map. The launch file loads the map from the installed copy, so a map saved without a rebuild isn't found. Commit the map (`maze.yaml` and `maze.pgm`) in a pull request that same day, so everyone else has it too.

**4. Check that the map lines up with the grid.** Start everything, with the robot back on cell (0,0) facing east:

```bash
ros2 launch maze_pusher robot.launch.py robot:=<robot name>
ros2 run maze_pusher mission --ros-args -p mode:=measure      # second terminal
```

Measure mode tells AMCL the robot is at the center of cell (0,0) facing east, so only start it with the robot there. Wait until it prints `AMCL accepted the start pose`.

Open RViz (`rviz2`), set the fixed frame to `map`, and add a Map display (`/map`), a TF display, and a MarkerArray display (`/maze_pusher/markers`). The black lines are the walls from `maze.py`. They should sit on the walls in the map. If they are shifted or turned, measure the shift and angle and put them in `MAP_TO_GRID` in `maze.py`, then restart both nodes. Even 1° matters for the far cells. With a Cartographer map, expect a shift of about 3 cm: Cartographer puts the map's origin at the robot's IMU, which sits 3.2 cm behind `base_link`, so start from `MAP_TO_GRID = Pose(0.032, 0.0, 0.0)`. A shift that small is hard to see in RViz, so confirm it in step 5 with the block on a taped cross. The drawn map from `make_map` needs no shift.

**5. Measure how accurate a box position is.** Still in measure mode, put the block on 3 or 4 taped cell centers in turn, and drive up to it from different cells. Every 2 seconds the terminal prints the block's estimated center, cell, and rotation. Compare them with the tape. Set `SHORTFALL_NOISE` in `settings.py` just above the spread you see. If the centers are off by more than 2–3 cm, tune AMCL in a copy of its parameter file (for example, lower `update_min_d`) before trusting the 5 cm checks. If the rotation jumps around by 10° or more, the 50 mm tags are too small to read reliably at that distance; switch to the 150 mm set (IDs 6 and 7).

**6. Test pushes.** Run layout L1 a few times (see "Every run" below) and look at the CSV logs. Each push records where the box was planned to go and where it was measured. Also compare the odometry push distance with the tape to see how much the wheels slip.

**7. Update the simulator.** Put what you measured into the CAPITAL numbers at the top of `src/maze_pusher/maze_pusher/sim/world.py`: tag range, slip, and AMCL error. Then the simulator predicts the real robot better for the rest of the project.

## Every run

1. Put the boxes on their taped cell centers for the layout (the plan's Section 9 table, or `LAYOUTS` in `maze.py`).
2. Put the robot on the center of cell (0,0), facing east.
3. Terminal 1: `ros2 launch maze_pusher robot.launch.py robot:=<robot name>`. Wait for `Managed nodes are active`.
4. Terminal 2, to record everything for later. Use a new name each run, because recording refuses to overwrite an existing folder:

   ```bash
   ros2 bag record -o ~/maze_pusher_logs/run_L2_01 /tf /tf_static /scan /odom /cmd_vel /aruco_markers /amcl_pose /maze_pusher/markers
   ```

5. Terminal 3: `ros2 run maze_pusher mission --ros-args -p layout:=L2`. The robot doesn't move until the terminal prints `AMCL accepted the start pose`.
6. Ctrl-C in terminal 3 stops the robot at any time, and still saves that run's log as STOPPED. Closing the terminal does the same. Keep a hand near the robot anyway (see "Safety first" above).
7. When it finishes, measure the block's center against the floor tape with a ruler and write it down. A run passes if it is within 5 cm. Copy the CSV log from `~/maze_pusher_logs/` into `results/`. Put the rosbag (also in `~/maze_pusher_logs/`) and the video in the team Drive folder.

For the videos, record one uncut run per layout with RViz's view of the plan inset in a corner (plan Section 9).

**Volunteer runs (stretch tier).** The robot never reads where the boxes are from the layout; it finds them itself. The layout name only tells it whether an obstacle is in play, and it names the log file. So for boxes placed by a volunteer, use `layout:=L2` for the block alone, or `layout:=L3` with the obstacle, and then rename the log. The robot will deliver the block or say UNSOLVABLE without pushing; both count as correct.

## If something goes wrong

| What you see | Likely cause |
| --- | --- |
| `waiting for TF odom and map -> base_link` | AMCL hasn't started or isn't localized, the map didn't load, or Cartographer is still running. |
| `waiting for AMCL to accept the start pose` | AMCL isn't active yet (wait for `Managed nodes are active`), `/scan` isn't publishing (check `ros2 topic hz /scan`), or the map didn't load. The mission resends the start pose every half second until AMCL takes it. |
| `odometry stopped updating` | The robot's bringup crashed or the Wi-Fi link is struggling. The mission stops the robot and carries on when odometry comes back. If it keeps happening, see the next row. |
| Pushes overshoot, RViz lags, or odometry keeps stalling | Raw camera images can flood the Wi-Fi link. Lower the camera's frame rate in the usb_cam settings on the robot (10–15 fps is plenty). |
| `can't see the block` every time | Wrong tag ID or tag size for the detector's table, `robot:=` doesn't match the camera topic (see the top of Session 1), or the box is closer than the camera can read. Try a bigger `BACKUP_MARGIN`. |
| Box positions off by the same amount everywhere | The camera numbers in `settings.py`, or `MAP_TO_GRID` in `maze.py`. |
| The robot stops a little short of a heading and sits there | The wheels ignore very slow turns. Raise `MIN_TURN_RATE`. |
| Pushes always stop short or go too far | `PUSH_SHORT`, or wheel slip. The top-up push covers small shortfalls. |
| The robot swerves while pushing | Lower `K_POINT`, or raise `OFFSET_L` (plan Section 7). |
