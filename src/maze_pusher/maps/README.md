# Maps

Save the maze map from Session 1 here as `maze.yaml` and `maze.pgm`, then rebuild (`colcon build`). The robot launch file loads `maze.yaml` from here by default. Make the map with both boxes out of the maze and the robot at the center of cell (2,0) facing east (see `docs/ROBOT_DAY.md`). A new map needs a new `MAP_TO_GRID` in `maze.py`: the current `(-0.745, -0.015)` only fits the map saved on 12/5. After setting it, run `ros2 run maze_pusher fill_map src/maze_pusher/maps/maze` and rebuild. It draws in the walls from `maze.py` that the scan missed (on 12/5, the wall between (0,1) and (1,1)), and keeps the untouched scan as `maze_scan.pgm`.

`maze_drawn.yaml` and `maze_drawn.pgm` are a map drawn straight from `maze.py` by `make_map`, with 1 inch pixels, in the same frame as the scan. Use it with `map:=maze_drawn` when every panel sits on its tape line. Draw it again after changing `MAP_TO_GRID`.
