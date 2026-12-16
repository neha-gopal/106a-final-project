"""Lets scripts in sim/ import maze_pusher without a colcon build."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src" / "maze_pusher"))
