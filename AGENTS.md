# Notes for AI helpers

This is a student team's repo for the C106A final project. Keep everything simple and student level.

- Follow `HOW_WE_WORK.md`: work on a branch, never push to `main`, and open a pull request.
- Our own code goes in `src/maze_pusher/`. Do not edit `src/ros2_aruco/` (staff code).
- Do not add new top-level folders, frameworks, or tools unless the team asks.
- Do not commit build outputs, rosbags, videos, or large files.
- If you add or move files, keep the folder table in `README.md` correct.
- `docs/project_plan.pdf` is the source of truth for what we are building.
- Numbers we measure or tune go in `src/maze_pusher/maze_pusher/settings.py`, not in the code. The two exceptions are `MAP_TO_GRID` in `maze.py` and the simulator's guesses about the real world (CAPITAL names in `sim/world.py`).
- Only `mission_node.py`, `sim_node.py`, `launch_parts.py`, and `launch/` may import ROS; keep everything else plain Python so it runs in the simulator and the tests.
- Run `python3 -m pytest src/maze_pusher/test` before opening a pull request.
