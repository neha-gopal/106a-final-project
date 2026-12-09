"""Every number we measure or tune on the robot, in one place.

The robot code, the launch files, and the simulator all read this file, so
after Session 1 you change a number here once and everything follows.
Units are meters, seconds, and radians unless a name ends in _DEG.

Two kinds of numbers live elsewhere: where the map sits on the grid
(MAP_TO_GRID in maze.py), and the simulator's guesses about the real world
(the CAPITAL names at the top of sim/world.py).
"""

# ---- Camera: measure these on the robot (plan Section 4) ----
CAMERA_X = 0.115          # camera lens ahead of base_link (Lab 4's placeholder)
CAMERA_Z = 0.0            # camera lens above base_link (Lab 4's placeholder)
CAMERA_TILT_DEG = 0.0     # how far the camera points down
TAG_MIN_X = 0.265         # closest a tag still reads steadily: the tf2_echo x, from base_link (ROBOT_DAY step 2). Over 0.33 the robot won't walk into cells it couldn't see

# ---- Tags ----
# Every box has the SAME tag ID on all four sides. The staff detector
# (src/ros2_aruco) ignores marker_size for IDs 1-11: it always treats
# 1-5 and 11 as 50 mm tags and 6-10 as 150 mm tags. So:
#   50 mm tags  -> block 1, obstacle 5
#   150 mm tags -> block 6, obstacle 7
BLOCK_TAG = 1
OBSTACLE_TAG = 5
MARKER_SIZE = 0.05        # only used for tag IDs outside 1-11

# ---- Robot and boxes ----
BODY_FRONT = 0.04         # front of the robot body ahead of base_link
BODY_BACK = 0.098         # back of the robot body behind base_link (the caster end)
BODY_HALF_WIDTH = 0.089   # half the robot's width, wheels included
BOX_SIZE = 0.0508         # box width, 2 inches; each tag is centered on a side

# ---- Driving (plan Section 7) ----
WALK_SPEED = 0.15         # m/s between pushes
PUSH_SPEED = 0.08         # m/s while pushing
BACKUP_SPEED = 0.08       # m/s backing up after a push
OFFSET_L = 0.10           # point-offset distance l (Lab 8)
K_POINT = 1.5             # point-offset gain k, 1/s
K_TURN = 2.0              # heading gain, 1/s
MAX_TURN_RATE = 1.0       # rad/s; the most a drive or back-up may steer
TURN_RATE = 0.4           # rad/s, the top speed of a turn in place. The LiDAR sweeps 5 times a second, so at 1.0 the robot
                          # turned 11 degrees during one sweep and AMCL matched a smeared scan; at 0.4 it is under 5 degrees
MIN_TURN_RATE = 0.15      # rad/s; slower than this the real wheels may not move
STILL_SCAN_TIME = 0.5     # s the robot stands still after each turn while AMCL updates from a still scan
MIN_DRIVE_SPEED = 0.012   # m/s; the TurtleBot rounds speeds down to 0.01 m/s steps, so slower is 0
TURN_TOLERANCE_DEG = 1.5
TURN_CHECK_DEG = 8        # after a turn, AMCL's heading must be this close to the goal, or the turn is redone (stuck turns were 17-56 off)
TURN_RETRIES = 2          # redo a turn this many times; still off after that means stuck (back up and replan)
UNSTICK_STEP = 0.06       # m; before redoing a stuck turn, move this far away from the nearest wall
MAX_PUSH_TILT_DEG = 5     # a push steers an off-center box back, tilting at most this far from the grid
PUSH_SHORT = 0.02         # a push aims to leave the box this far short of the cell center
TOPUP_SHORT = 0.01        # a top-up push aims for this

# ---- Checking after each push (plan Section 7, outer loop) ----
LOOK_TIME = 1.0           # seconds standing still to collect tag detections
BACKUP_MARGIN = 0.05      # back up this far past the cell center so the tag is far enough to read
MIN_DETECTIONS = 5        # fewer than this and the box counts as not seen
SHORTFALL_NOISE = 0.03    # a box farther short than this gets a top-up push
TURNED_LIMIT_DEG = 15     # a box turned more than this must be squared by the next push
DONE_TOLERANCE = 0.05     # the block counts as on target within this distance
SEARCH_PAUSE = 1.0        # seconds at each heading while searching for boxes
MAX_LOOKOUTS = 8          # extra cells to search from when a box is still missing

# ---- SLAM instead of AMCL (robot.launch.py localization:=slam or cartographer) ----
SLAM_TRAVEL = 0.10        # m; slam_toolbox adds a scan after the robot drives this far (its default 0.5 m skips most 40 cm moves)
SLAM_SETTLE = 2.0         # s the robot stands still on the start cross before the grid is placed

# ---- Giving up and recovering (plan Section 8) ----
ODOM_TIMEOUT = 0.5        # s; if odometry stops updating this long, stop the robot
MAP_TIMEOUT = 1.0         # s; the same for localization's map -> odom correction (AMCL re-sends it with every scan)
MAX_PUSHES = 20           # stop with FAILED after this many pushes (top-ups don't count; MAX_TOPUPS limits them)
MAX_TOPUPS = 2            # top-up pushes allowed in a row on one box
MAX_TIMEOUTS = 3          # stop with FAILED when this many moves take too long: the robot is probably stuck
RECOVER_BACKUP = 0.10     # back up this far when a move times out or a box can't be seen
WALL_STOP = 0.12          # stop backing up when a wall is this close behind the robot's back (LiDAR or maze layout).
                          # Keep it over 0.10: the LDS-02 LiDAR can't see anything nearer than 16 cm, which is 9.4 cm straight behind
                          # the back. Its slanted beams still see a flat wall down to 5 cm; closer than that, the mission's map of
                          # the maze walls (maze.WALL_POINTS) catches it
MAP_SIDE_ERROR = 0.04     # how far AMCL's pose can be off sideways; the maze-layout wall check ignores walls this close
                          # to the robot's sides, so a corridor's side wall never looks like it is behind the robot
