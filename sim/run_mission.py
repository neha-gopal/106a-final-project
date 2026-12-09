"""Watch our real mission code run in the simulator.

    python3 sim/run_mission.py L3               # any layout: L1, L3, L4, L5
    python3 sim/run_mission.py L3 --seed 4      # different noise
    python3 sim/run_mission.py L1 --no-window   # just print what happened
    python3 sim/run_mission.py L3 --gif sim/demo.gif
"""
import argparse

import setup_path  # noqa: F401
from maze_pusher import maze
from maze_pusher.sim.runner import run


def watch(args):
    """Run with a window (or into a GIF), redrawing every so often."""
    import matplotlib
    if args.gif:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import PillowWriter
    from viewer import Viewer

    writer = PillowWriter(fps=12) if args.gif else None
    period = 0.5 if args.gif else 0.1   # seconds of simulated time between drawings
    view, next_frame = None, 0.0

    def on_tick(sim, mission):
        nonlocal view, next_frame
        if view is None:
            title = f"{args.layout}: our mission code in the simulator"
            view = Viewer(sim, title=title, mission=mission)
            if writer:
                writer.setup(view.fig, args.gif, dpi=60)
        if sim.time >= next_frame:
            next_frame += period
            view.draw()
            if writer:
                writer.grab_frame()
            else:
                plt.pause(0.001)

    sim, mission = run(args.layout, seed=args.seed, on_tick=on_tick)
    view.draw()
    if writer:
        for _ in range(18):  # hold the last picture for a moment
            writer.grab_frame()
        writer.finish()
    return sim, mission


def main():
    parser = argparse.ArgumentParser(description="Run the mission in the simulator.")
    parser.add_argument("layout", nargs="?", default="L1")
    parser.add_argument("--seed", type=int, default=0, help="change this to get different noise")
    parser.add_argument("--no-window", action="store_true", help="don't draw anything")
    parser.add_argument("--gif", help="save the run as a GIF here instead of showing a window")
    args = parser.parse_args()

    if args.no_window:
        sim, mission = run(args.layout, seed=args.seed)
    else:
        sim, mission = watch(args)
    for when, text in mission.events:
        print(f"{when:6.1f} s  {text}")
    if mission.result == "UNSOLVABLE":
        print("the mission said UNSOLVABLE (a pass for L4, which has no plan)")
    elif "block" in sim.boxes:
        print(f"the block is really {100 * sim.block_error():.1f} cm from the target center (pass: within 5 cm)")
    if maze.LAYOUTS[args.layout].get("leave"):
        cell = maze.cell_of(sim.robot.x, sim.robot.y)
        print(f"the robot really ended in cell {cell} (pass: the exit, {maze.EXIT})")
    if not (args.no_window or args.gif):
        import matplotlib.pyplot as plt
        plt.show()


if __name__ == "__main__":
    main()
