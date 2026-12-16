import pathlib
import sys

# so the tests can import maze_pusher without building the ROS package
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
