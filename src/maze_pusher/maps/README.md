# Maps

Save the maze map from Session 1 here as `maze.yaml` and `maze.pgm`, then rebuild (`colcon build`). The robot launch file loads `maze.yaml` from here by default. Make the map with both boxes out of the maze and the robot at the center of cell (2,0) facing east (see `docs/ROBOT_DAY.md`). A new map needs a new `MAP_TO_GRID` in `maze.py`: the current `(-0.72, 0.01)` only fits the map saved on 12/5.
