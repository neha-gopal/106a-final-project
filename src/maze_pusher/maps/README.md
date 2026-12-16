# Maps

`maze.yaml` / `maze.pgm` is the default map: a Cartographer scan of the empty maze from 12/5, with the walls the scan missed drawn back in by `fill_map` (the wall between (0,1) and (1,1) was missing). The raw scan is kept as `maze_scan.pgm`.

`maze_drawn.yaml` / `maze_drawn.pgm` is drawn straight from `maze.py` by `make_map`, with 1 inch pixels, in the same frame as the scan. Use it with `map:=maze_drawn` if every wall panel sits on its tape line.

If you make a new map, save it here as `maze.yaml` / `maze.pgm` and delete `maze_scan.pgm`, since `fill_map` starts from that file if it exists. Then line up `MAP_TO_GRID` in `maze.py` again, and from the top of the repo run `ros2 run maze_pusher fill_map src/maze_pusher/maps/maze`, redraw the other map with `ros2 run maze_pusher make_map src/maze_pusher/maps/maze_drawn`, and rebuild.
