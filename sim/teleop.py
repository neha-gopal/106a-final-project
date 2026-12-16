"""Drive the simulated TurtleBot with the keyboard, like turtlebot3_teleop.

    python3 sim/teleop.py        # layout L1
    python3 sim/teleop.py L3     # any layout: L1, L3, L4, L5, empty

Click the window first, then use:
    w / x   speed up forward / backward
    a / d   turn left / right faster
    s       stop
    q       quit
"""
import sys

import setup_path  # noqa: F401
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from maze_pusher.sim.world import MAX_V, MAX_W, MazeSim
from viewer import Viewer

# matplotlib binds s to save by default
plt.rcParams["keymap.save"] = [k for k in plt.rcParams["keymap.save"] if k != "s"]


def main():
    layout = sys.argv[1] if len(sys.argv) > 1 else "L1"
    sim = MazeSim(layout)
    view = Viewer(sim, title=f"{layout}   w/x faster/slower   a/d turn   s stop   q quit")
    speed = {"v": 0.0, "w": 0.0}

    def on_key(event):
        if event.key == "w":
            speed["v"] = min(speed["v"] + 0.02, MAX_V)
        elif event.key == "x":
            speed["v"] = max(speed["v"] - 0.02, -MAX_V)
        elif event.key == "a":
            speed["w"] = min(speed["w"] + 0.2, MAX_W)
        elif event.key == "d":
            speed["w"] = max(speed["w"] - 0.2, -MAX_W)
        elif event.key == "s":
            speed["v"] = speed["w"] = 0.0
        sim.cmd_vel(speed["v"], speed["w"])

    def frame(_):
        sim.step(0.05)
        view.draw()

    view.fig.canvas.mpl_connect("key_press_event", on_key)
    animation = FuncAnimation(view.fig, frame, interval=50, cache_frame_data=False)  # noqa: F841
    plt.show()


if __name__ == "__main__":
    main()
