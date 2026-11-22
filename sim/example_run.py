"""Push the block in layout L1 to the target with a fixed list of moves.

This shows how code talks to the simulator. The moves are hard-coded and the
turn and drive functions are simple stand-ins. Our real planner, box
estimator, and push controller replace them.

    python3 sim/example_run.py                   # watch it
    python3 sim/example_run.py --no-window       # just print the result
    python3 sim/example_run.py --gif sim/demo.gif
"""
import argparse
import math

from geometry import wrap
from world import DT, MazeSim

EAST, NORTH = 0.0, math.pi / 2


class Run:
    """Steps the simulator and keeps the window or GIF up to date."""

    def __init__(self, sim, view=None, gif_writer=None, frame_period=0.1):
        self.sim, self.view, self.gif_writer = sim, view, gif_writer
        self.frame_period = frame_period
        self.next_frame = 0.0

    def tick(self):
        self.sim.step()
        if self.view is not None and self.sim.time >= self.next_frame:
            self.next_frame += self.frame_period
            self.view.draw()
            if self.gif_writer is not None:
                self.gif_writer.grab_frame()
            else:
                import matplotlib.pyplot as plt
                plt.pause(0.001)


def stop(run, seconds=0.3):
    run.sim.cmd_vel(0.0, 0.0)
    for _ in range(round(seconds / DT)):
        run.tick()


def turn_to(run, heading, timeout=10.0):
    """Turn in place until odometry says we face heading."""
    sim, end = run.sim, run.sim.time + timeout
    while sim.time < end:
        error = wrap(heading - sim.odom().theta)
        if abs(error) < math.radians(1) and abs(sim.w) < 0.05:
            break
        sim.cmd_vel(0.0, max(-1.0, min(1.0, 2.0 * error)))
        run.tick()
    stop(run)


def straight(run, distance, speed, heading, timeout=20.0):
    """Drive straight forward (distance > 0) or backward (distance < 0), holding the heading."""
    sim, end = run.sim, run.sim.time + timeout
    start = sim.odom()
    sign = 1 if distance > 0 else -1
    while sim.time < end:
        now = sim.odom()
        if math.hypot(now.x - start.x, now.y - start.y) >= abs(distance):
            break
        sim.cmd_vel(sign * speed, 2.0 * wrap(heading - now.theta))
        run.tick()
    stop(run)


def look(run, seconds=1.0):
    """Stand still and collect fresh tag detections."""
    run.sim.tag_detections()
    stop(run, seconds)
    return run.sim.tag_detections()


def push_block_L1(run):
    """The plan's L1 solution: walk to the cell under the block, then 2 pushes north."""
    straight(run, 0.80, 0.15, EAST)    # walk (0,0) -> (2,0)
    turn_to(run, NORTH)
    straight(run, 0.40, 0.15, NORTH)   # walk (2,0) -> (2,1), right below the block
    # Each push stops base_link 16 cm short of the block's new cell center, then backs up
    # 34 cm so the block's tag is far enough away for the camera to read it again.
    for push, distance in ((1, 0.64), (2, 0.74)):
        straight(run, distance, 0.08, NORTH)
        straight(run, -0.34, 0.08, NORTH)
        seen = look(run)
        print(f"after push {push}: {len(seen)} tag detections, tag ids {sorted({d.id for d in seen})}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--no-window", action="store_true", help="don't draw anything")
    parser.add_argument("--gif", help="save the run as a GIF here instead of showing a window")
    parser.add_argument("--seed", type=int, default=0, help="change this to get different noise")
    args = parser.parse_args()

    sim = MazeSim("L1", seed=args.seed)
    if args.no_window and not args.gif:
        push_block_L1(Run(sim))
    else:
        import matplotlib
        if args.gif:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.animation import PillowWriter
        from viewer import Viewer
        view = Viewer(sim, title="L1: example run with hard-coded moves")
        if args.gif:
            writer = PillowWriter(fps=12)
            with writer.saving(view.fig, args.gif, dpi=70):
                push_block_L1(Run(sim, view, writer, frame_period=0.3))
        else:
            push_block_L1(Run(sim, view))

    error = sim.block_error()
    verdict = "PASS" if error < 0.05 else "FAIL"
    print(f"block center ended {100 * error:.1f} cm from the target center: {verdict} (plan: within 5 cm)")
    if not (args.no_window or args.gif):
        plt.show()
    return error


if __name__ == "__main__":
    main()
