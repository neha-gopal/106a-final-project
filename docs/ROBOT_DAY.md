# Robot day guide

Robot time is short (3 future hours per team), so do everything you can before the session, and follow these steps in order once you have the robot. Every command runs from the top folder of the repo on a lab computer, after `colcon build` and `source install/setup.bash`.

## Before the session

1. Pull `main` and build on a lab computer. Then check that the whole system runs there against the simulator, with no robot:

   ```bash
   ros2 launch maze_pusher sim.launch.py layout:=L1 mission:=true
   ```

   The mission should print its plan and finish with `DONE` after about 90 seconds. If it doesn't, fix that first. It is much cheaper than finding it on robot time.

2. Build the maze from the drawing at the top of `src/maze_pusher/maze_pusher/maze.py`: a 4×4 grid of 16 inch cells, walls at least 25 cm tall, and every wall position marked with floor tape. Mark each cell center with a small cross of tape. You will place boxes and the robot on these crosses.

3. Print the tags. Each box carries the **same tag ID on all four sides**. The staff tag detector ignores `marker_size` for IDs 1 to 11: it always treats IDs 1–5 and 11 as 50 mm tags, and IDs 6–10 as 150 mm tags. So use one of these two pairs, and set `BLOCK_TAG` and `OBSTACLE_TAG` in `src/maze_pusher/maze_pusher/settings.py` to match.

   | Tag size | Block | Obstacle |
   | --- | --- | --- |
   | 50 mm (low box) | ID 1, four copies | ID 5, four copies |
   | 150 mm (tall box) | ID 6, four copies | ID 7, four copies |

   The files are in `hardware/aruco_tags/`. Print on white paper, leave a white border about one tag-square wide, and center a tag on each side of the box.

## Session 1: measure, map, and test pushes

Start the robot the same way as in Lab 4: power it on, `ping <robot name>`, then `ssh <robot name>@<robot name>` (the password is in Lab 4). In that ssh terminal run `ros2 launch turtlebot3_bringup robot.launch.py`, and in a second ssh terminal run `ros2 launch usb_cam usb_cam.launch.py`. Our launch file replaces Lab 4's `tag_launch.py`, so don't run that one.

On the lab computer, run `ros2 topic list | grep image_raw`. If you see `/<robot name>/image_raw`, pass `robot:=<robot name>` to every `robot.launch.py` command below. If you see just `/image_raw`, leave `robot:=` out.

**1. Point the camera and measure it.** First tilt the camera down a little, so the floor about 20 cm in front of the robot shows at the bottom of the picture (check with `rqt_image_view`). Then, with a ruler, measure how far the camera lens is ahead of `base_link` (the point midway between the wheels), how high it is above `base_link` (which sits about 1 cm above the floor), and how far it tilts down (a camera tilted up gets a negative number). Put the three numbers in `settings.py` (`CAMERA_X`, `CAMERA_Z`, `CAMERA_TILT_DEG`) and rebuild. Both launch files read them from there.

**2. Check the camera transform.** Start the camera and the tag detector without localization:

```bash
ros2 launch maze_pusher robot.launch.py robot:=<robot name> localization:=false
```

In a second terminal, hold a box in front of the robot and compare the tag's distance with a tape measure at 30, 50, and 100 cm:

```bash
ros2 run tf2_ros tf2_echo base_link ar_marker_1
```

The `x` value is measured from `base_link` (midway between the wheels), not from the lens, so measure the tape from there too. It should match to within a centimeter or two. If every distance is off by about 3 times, the tag ID and tag size don't match (see the table above). If the image blurs while the camera refocuses, turn autofocus off with `v4l2-ctl`, as the plan says.

Then check that the camera points straight ahead. Put the robot on the start cross facing east, and a box on the center of the cell ahead, (3, 0). The `y` value should be within about 1 cm of 0. If it reads 2 cm or more, the camera is turned a little on its mount: every box then looks shifted to one side, and every push hits it off-center the same way. Twist the camera until `y` is near 0, then check `x` again.

Then find the closest a tag still reads. Slide the box slowly toward the robot until `tf2_echo` stops updating steadily (gaps of a second or more). Put the last steady `x` into `TAG_MIN_X` in `settings.py` and rebuild. Use the `x` from `tf2_echo` as it is: it is already measured from `base_link`, the same point the code uses. **Don't skip this.** If the number is left at its default but the real camera can't read that close, the robot believes it can see a box in the next cell, and it can walk into a box it never saw. When the mission starts, it prints `TAG_MIN_X = ...: the camera reads the next cell` or `can't read the next cell`, so you can check which one it believes. If it's over 0.33, tilt the camera down more and measure again; otherwise every layout stops at the first search.

**3. Make the map.** The map saved on 12/5 is already in `src/maze_pusher/maps/`, with `MAP_TO_GRID` set and the wall the scan missed drawn in. Only make a new one if the maze was rebuilt or moved, and then step 4 (`MAP_TO_GRID` and `fill_map`) is required. Take both boxes out. Put the robot on the center of cell (2,0), in the gap in the bottom wall, facing east. Start mapping with Lab 4's launch file and drive slowly through every corridor:

```bash
ros2 launch turtlebot_controller slam_launch.py
```

Then save the map into our package and stop Cartographer (Ctrl-C). Cartographer and AMCL must never run together, because both publish the map to odom transform.

```bash
ros2 run nav2_map_server map_saver_cli -f src/maze_pusher/maps/maze
colcon build --packages-select maze_pusher
```

A second map, drawn straight from `maze.py`, is installed too. It puts every wall exactly where the plan does, so it only fits if every panel sits on its tape line. Step 4 says how to choose between the two. To use the drawn one, add `map:=maze_drawn` to every `robot.launch.py` command. It is drawn in the same frame as the 12/5 scan, so the same `MAP_TO_GRID` works with both maps and nothing else changes. If you ever change `MAP_TO_GRID`, draw it again:

```bash
ros2 run maze_pusher make_map src/maze_pusher/maps/maze_drawn
colcon build --packages-select maze_pusher
```

Rebuild after saving any map. The launch file loads the map from the installed copy, so a map saved without a rebuild isn't found.

**4. Check that the map lines up with the grid.** Start everything, with the robot back on cell (2,0) facing east. Put the point midway between the wheels (`base_link`) on the cross; it is about 3 cm ahead of the middle of the round top, so don't center the top:

```bash
ros2 launch maze_pusher robot.launch.py robot:=<robot name>
ros2 run maze_pusher mission --ros-args -p mode:=measure      # second terminal
```

Open RViz (`rviz2`), set the fixed frame to `map`, and add a Map display (`/map`), a TF display, a MarkerArray display (`/maze_pusher/markers`), and a LaserScan display (`/scan`). The black lines are the walls from `maze.py`, and the scan's dots are what the LiDAR sees. Turn the robot slowly in place with teleop (`ros2 run turtlebot3_teleop teleop_keyboard` in a third terminal). The dots should stay on the black lines all the way around. The gray map image may look half a pixel off from both (2.5 cm on the scan, about 1 cm on the drawn map). That's expected: AMCL reads every map pixel half a pixel off, and `MAP_TO_GRID` allows for it. With the scan map, if the dots are shifted or turned from the black lines by the same amount everywhere, measure the shift and angle and add them to `MAP_TO_GRID` in `maze.py`. Even 1° matters for the far cells. Then draw in any wall the scan missed, and rebuild:

```bash
ros2 run maze_pusher fill_map src/maze_pusher/maps/maze
colcon build --packages-select maze_pusher
```

It only adds walls from `maze.py` where the map has none within 10 cm, and keeps the untouched scan as `maze_scan.pgm`. Skip it for the drawn map, which already has every wall.

**Choose the map.** Start with the default, the 12/5 scan. On 12/5 its outer walls stood about 5 cm outside the plan's lines on every side, while the inside walls matched within about 3 cm. So first tape-measure the maze across row 2 (the second row from the top, which has no walls across it), from the inside of the west wall to the inside of the east wall. Built to the plan, it's about 162 cm (64 inches, less a panel's thickness); on 12/5 it was about 170 cm. If every panel now sits on its tape line, restart the launch with `map:=maze_drawn` and look at the dots again. Use the map whose walls the dots sit on, and pass the same `map:=` on every run. With every panel on its tape, the drawn map did best in the simulator: about 1 cm of position error, against about 4 cm for the 12/5 scan.

Then two quick checks:

1. Drive the robot onto 3 or 4 crosses with teleop. Measure mode prints the robot's position in the grid every 2 seconds. A cross is at 40.6 cm times its cell numbers, so the start cross (2,0) is at (81.3, 0.0). Each should be within about 2 cm. If every cross is off by the same amount, add that amount (printed minus cross) to `MAP_TO_GRID`, draw the drawn map again, and rebuild.
2. While the robot turns, run `ros2 topic hz /amcl_pose`. It should be close to `ros2 topic hz /scan`. If it's much slower, AMCL can't keep up with 5000 particles: lower `min_particles` and `max_particles` in `src/maze_pusher/config/amcl.yaml` to 2000 and rebuild.

**5. Measure how accurate a box position is.** Still in measure mode, put the block on 3 or 4 taped cell centers in turn, and drive up to it from different cells. Every 2 seconds the terminal prints the block's estimated center, cell, and rotation. Compare them with the tape. Set `SHORTFALL_NOISE` in `settings.py` just above the spread you see. If the centers are off by more than 2–3 cm, check the robot's own position on a cross first (step 4). If that is off too, the error is in localization (`MAP_TO_GRID`, the map, or AMCL's settings in `src/maze_pusher/config/amcl.yaml`), not the camera.

**6. Test pushes.** Run layout L1 a few times (see "Every run" below) and look at the CSV logs. Each push records where the box was planned to go and where it was measured. Also compare the odometry push distance with the tape to see how much the wheels slip.

**7. Update the simulator.** Put what you measured into the CAPITAL numbers at the top of `src/maze_pusher/maze_pusher/sim/world.py`: the farthest tag range, slip, and AMCL error. The closest tag range already comes from `TAG_MIN_X`, so don't change it there. Then the simulator predicts the real robot better for the rest of the project.

## Every run

1. Put the boxes on their taped cell centers for the layout (the plan's Section 9 table, or `LAYOUTS` in `maze.py`). For L5, also keep about half a meter of floor clear outside the gap in the top wall: the robot drives out to (1, 4) at the end.
2. Put the robot on cell (2,0), facing east, with the point midway between its wheels on the cross.
3. Terminal 1: `ros2 launch maze_pusher robot.launch.py robot:=<robot name>`, plus `map:=maze_drawn` if you chose the drawn map in step 4.
4. Terminal 2, to record everything for later:

   ```bash
   ros2 bag record -o ~/maze_pusher_logs/run_L1_01 /tf /tf_static /scan /odom /cmd_vel /aruco_markers /amcl_pose /maze_pusher/markers
   ```

5. Terminal 3: `ros2 run maze_pusher mission --ros-args -p layout:=L1`
6. Ctrl-C in terminal 3 stops the robot at any time, and still saves that run's log as STOPPED. Keep a hand near the robot anyway, the first few times you try this.
7. When it finishes, measure the block's center against the floor tape with a ruler and write it down. A run passes if it is within 5 cm. Copy the CSV log from `~/maze_pusher_logs/` into `results/`. Put the rosbag (also in `~/maze_pusher_logs/`) and the video in the team Drive folder.

For the videos, record one uncut run per layout with RViz's view of the plan inset in a corner (plan Section 9).

**Trying SLAM instead of AMCL.** AMCL is the default: it matches the LiDAR against the saved map, and that corrects the wheel odometry's drift. To have the robot build its map while it drives instead, pass `localization:=slam` (slam_toolbox, the SLAM Nav2 uses) or `localization:=cartographer` (Lab 4's Cartographer) to `robot.launch.py`, and the same value to the mission (`-p localization:=slam`). SLAM's map starts wherever the robot stands, so the mission puts the grid there and prints `grid placed`; don't touch the robot until then. That means restarting the launch before every run with the robot already on the cross, and lining it up carefully: 1° off at the start puts the far cells about 2 cm off. AMCL stays the default because it was more accurate in a simulator test, so compare SLAM against AMCL with the ruler before trusting it.

**Volunteer runs (stretch tier).** The robot never reads where the boxes are from the layout; it finds them itself. The layout name only tells it whether an obstacle is in play, and it names the log file. So for boxes placed by a volunteer, use `layout:=L1` for the block alone, or `layout:=L3` with the obstacle, and then rename the log. (`layout:=L5` also expects an obstacle, but it makes the robot leave through the top gap at the end, and it says UNSOLVABLE if a box would block the way out.) The robot will deliver the block or say UNSOLVABLE without pushing; both count as correct.

## If something goes wrong

| What you see | Likely cause |
| --- | --- |
| `waiting for TF odom -> base_link and map -> odom` | AMCL hasn't started or isn't localized, the map didn't load, or Cartographer is still running. |
| In RViz the scan's dots slide off the black lines and stay off, or the robot's position jumps | AMCL lost track. Put the robot back on the (2,0) cross and restart the launch. If it keeps happening, try TurtleBot3's own AMCL settings by adding `params_file:=stock` to the launch. |
| `can't see the block` every time | Wrong tag ID or tag size for the detector's table, `robot:=` doesn't match the camera topic (see the top of Session 1), or the box is closer than the camera can read. Try a bigger `BACKUP_MARGIN`. |
| Box positions off by the same amount everywhere | The camera numbers in `settings.py`, or `MAP_TO_GRID` in `maze.py`. |
| The robot stops a little short of a heading and sits there | The wheels ignore very slow turns. Raise `MIN_TURN_RATE`. |
| Pushes always stop short or go too far | `PUSH_SHORT`, or wheel slip. The top-up push covers small shortfalls. |
| The robot swerves while pushing | Lower `K_POINT`, or raise `OFFSET_L` (plan Section 7). |
| `can't see the block` after pushes, though `ros2 topic echo /aruco_markers` shows tags | The box is closer than the camera can read after the back-up. Try a bigger `BACKUP_MARGIN`, or tilt the camera down a little. |
| `package 'slam_toolbox' not found` or `package 'turtlebot3_cartographer' not found` | That SLAM isn't installed on this computer. Use the other one, or AMCL (the default). |
| Terminal 1 keeps printing `LaserRangeScan contains N range readings, expected M` | This robot's LiDAR changes its scan length, and slam_toolbox throws those scans away. Use `localization:=cartographer` or AMCL. |
| With SLAM, the black maze lines in RViz are turned or shifted from the walls | The robot wasn't on the (2,0) cross facing east when the mission started. Put it back, then restart the launch and the mission. |
| `waiting for AMCL to accept the start pose` and the robot never starts | AMCL isn't up, `/scan` isn't publishing, or the robot isn't on the (2,0) cross facing east. The mission keeps re-sending the start pose every half second until AMCL reports a pose within 10 cm and 10° of it. |
| `wall N cm behind the robot: stopped backing up` | A wall was close behind the robot during a back-up, so it stopped early instead of hitting it. The LiDAR or the maze layout (seen from AMCL's pose) said so, whichever wall was nearer. That's fine: the mission carries on from where it stopped. If it happens on every back-up, even with open space behind, either the scan is turned or mirrored (in RViz, set the fixed frame to `base_link` and check that the scan lines up with the real walls) or AMCL's pose is off (check that the robot sits on the black maze lines in RViz). |
| The robot backs into a wall and that message never appeared | Both checks missed it: the LiDAR isn't getting through and AMCL's pose is off. Check that `/scan` is publishing and that `ros2 run tf2_ros tf2_echo base_link base_scan` prints a transform, then check the robot's pose in RViz. To test the LiDAR, put the robot with a wall about 15 cm behind it and watch for the message on its next back-up. |
| `odometry stopped updating; stopped until it comes back` | The robot's bringup crashed or the Wi-Fi dropped. The robot stays stopped and carries on when odometry returns. |
| `localization stopped updating (is /scan publishing?); stopped until it comes back` | AMCL stopped sending its map → odom correction. It sends one with every LiDAR scan, so usually `/scan` stopped (the LiDAR or the Wi-Fi dropped) or AMCL crashed. Check `ros2 topic hz /scan`. The robot stays stopped and carries on when the correction comes back. |
| `FAILED: 3 moves took too long or went wrong; the robot may be stuck` | The robot kept getting stuck, for example on a wall corner or on a box it pushed sideways. Look at where it stopped. If it was driving into walls, check that it sits on the black maze lines in RViz (AMCL's pose or `MAP_TO_GRID` may be off). |
| `the turn ended N degrees off (stuck on a wall?); stepping away from the wall and turning again` | After a turn, AMCL says the robot doesn't face where odometry thinks: its back scraped a wall, and the wheels kept turning while the robot didn't. It moves 6 cm away from the nearest wall and turns again. Once in a while is fine. If it happens after most turns with open space around, AMCL's heading is off (check the scan against the black lines in RViz), or raise `TURN_CHECK_DEG` a little. |
| `was about to drive into cell (c, r), where a box is or should be` | A drive headed into a box's cell, usually right after a turn that went wrong. The robot stopped, backed out, and replanned, so it never ends up past a box and trapped behind it. |
| `the walk out ended in cell (c, r), not the exit` | L5 only: AMCL says the walk out of the maze stopped short. The robot replans the walk from where it is. |
| `FAILED: couldn't back away from the block: it's probably right in front of the robot` | After a push, the back-ups couldn't get the robot out of the cell the block went into, so the camera is too close to read it. The robot stops instead of turning on top of the block. Check where the walls really are behind the robot (the `wall N cm behind` messages before it). |
| `could not find the block (the camera can't read a tag in the next cell ...)` | `TAG_MIN_X` in `settings.py` is more than 0.33, so the robot can't check that the next cell is empty and won't walk into it. Tilt the camera down until a tag in the next cell reads, measure again (Session 1 step 2), and lower `TAG_MIN_X`. |
