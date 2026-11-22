import pathlib
import sys

# Lets the tests import maze_pusher on a laptop without building the ROS package.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
