"""Measured and tuned numbers, shared by the robot code, launch files, and simulator.

Units are m, s, and rad unless the name ends in _DEG. MAP_TO_GRID is in maze.py
and the simulator's own constants are at the top of sim/world.py.
"""

# ---- Camera ----
CAMERA_X = 0.115          # lens ahead of base_link (Lab 4 placeholder)
CAMERA_Z = 0.0            # lens above base_link (Lab 4 placeholder)
CAMERA_TILT_DEG = 0.0     # downward tilt
TAG_MIN_X = 0.265         # closest a tag still reads steadily, x from base_link (tf2_echo)

# ---- Tags ----
# Each box has the same tag ID on all four sides. The staff detector
# (src/ros2_aruco) ignores marker_size for IDs 1-11: 1-5 and 11 are always
# 50 mm, 6-10 are 150 mm.
#   50 mm tags:  block 1, obstacle 5
#   150 mm tags: block 6, obstacle 7
BLOCK_TAG = 1
OBSTACLE_TAG = 5
MARKER_SIZE = 0.05        # only used for IDs outside 1-11

# ---- Robot and boxes ----
BODY_FRONT = 0.04         # front of body ahead of base_link
BODY_BACK = 0.098         # back of body (caster end) behind base_link
BODY_HALF_WIDTH = 0.089   # wheels included
BOX_SIZE = 0.0508         # 2 in; tags are centered on each side

# ---- Driving ----
WALK_SPEED = 0.15         # m/s between pushes
PUSH_SPEED = 0.08         # m/s
BACKUP_SPEED = 0.08       # m/s
OFFSET_L = 0.10           # point-offset distance l (Lab 8)
K_POINT = 1.5             # point-offset gain, 1/s
K_TURN = 2.0              # heading gain, 1/s
MAX_TURN_RATE = 1.0       # rad/s, steering limit while driving or backing up
TURN_RATE = 0.4           # rad/s, turn in place. At 1.0 the robot turned 11 deg per 5 Hz LiDAR sweep and AMCL got smeared scans
MIN_TURN_RATE = 0.15      # rad/s; below this the wheels may not move
STILL_SCAN_TIME = 0.5     # s to stand still after a turn so AMCL gets a clean scan
MIN_DRIVE_SPEED = 0.012   # m/s; TurtleBot rounds to 0.01 m/s steps
TURN_TOLERANCE_DEG = 1.5
TURN_CHECK_DEG = 8        # redo a turn if AMCL heading is further off (stuck turns were 17-56 deg off)
TURN_RETRIES = 2          # then treat it as stuck: back up and replan
UNSTICK_STEP = 0.06       # m to move away from the nearest wall before retrying a stuck turn
MAX_PUSH_TILT_DEG = 5     # max tilt off the grid when steering an off-center box back
PUSH_SHORT = 0.02         # aim the box this far short of the cell center
TOPUP_SHORT = 0.01        # same, for top-up pushes

# ---- Checking after each push ----
LOOK_TIME = 1.0           # s collecting tag detections
BACKUP_MARGIN = 0.05      # back up this far past the cell center so the tag is readable
MIN_DETECTIONS = 5        # fewer means the box wasn't seen
SHORTFALL_NOISE = 0.03    # box short by more than this gets a top-up push
TURNED_LIMIT_DEG = 15     # box turned more than this gets squared by the next push
DONE_TOLERANCE = 0.05     # DONE only needs the target cell; past this the message says to measure
SEARCH_PAUSE = 1.0        # s at each heading when searching
MAX_LOOKOUTS = 8          # extra cells to search from

# ---- SLAM (localization:=slam or cartographer) ----
SLAM_TRAVEL = 0.10        # m between slam_toolbox scans (default 0.5 m skips most of our 40 cm moves)
SLAM_SETTLE = 2.0         # s on the start cross before placing the grid

# ---- Timeouts and recovery ----
ODOM_TIMEOUT = 0.5        # s without odometry before stopping
MAP_TIMEOUT = 1.0         # s without a map -> odom update (AMCL sends one per scan)
MAX_PUSHES = 20           # give up after this many (top-ups not counted)
MAX_TOPUPS = 2            # in a row on one box
MAX_TIMEOUTS = 3          # move timeouts before giving up (probably stuck)
RECOVER_BACKUP = 0.10     # back up this far after a timeout or a lost box
WALL_STOP = 0.12          # stop backing up this close to a wall. Keep > 0.10: the LDS-02 can't see closer than 16 cm
                          # (9.4 cm behind the back), so very close walls come from maze.WALL_POINTS instead
MAP_SIDE_ERROR = 0.04     # how far AMCL can be off sideways; the back-up check ignores maze walls this close to the sides
