"""Lets the scripts in sim/ import our robot code from src/maze_pusher without building ROS."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src" / "maze_pusher"))
