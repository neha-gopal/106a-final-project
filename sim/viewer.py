"""Draws the simulator with matplotlib."""
import math

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon, Rectangle, Wedge

import maze
from geometry import transform
from world import BODY, BOX_SIZE, CAMERA_FOV, CAMERA_MOUNT, CAMERA_X, TAG_RANGE, Pose

BOX_COLORS = {"block": "#3d3d3d", "obstacle": "#e8833a"}
BOX_LETTERS = {"block": "B", "obstacle": "O"}


class Viewer:
    def __init__(self, sim, title=""):
        self.sim = sim
        self.fig, self.ax = plt.subplots(figsize=(6, 6.4))
        ax = self.ax
        h = maze.CELL / 2
        top = maze.CELL * maze.SIZE - h
        ax.set_xlim(-h - 0.05, top + 0.05)
        ax.set_ylim(-h - 0.05, top + 0.05)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=10)
        ticks = [maze.CELL * i for i in range(maze.SIZE)]
        ax.set_xticks(ticks, [str(i) for i in range(maze.SIZE)])
        ax.set_yticks(ticks, [str(i) for i in range(maze.SIZE)])
        ax.tick_params(length=0, labelsize=8, colors="#888")
        for spine in ax.spines.values():
            spine.set_visible(False)
        for i in range(maze.SIZE + 1):
            g = maze.CELL * i - h
            ax.plot([g, g], [-h, top], color="#e4e4e4", lw=0.8, zorder=0)
            ax.plot([-h, top], [g, g], color="#e4e4e4", lw=0.8, zorder=0)
        tx, ty = maze.cell_center(maze.TARGET)
        ax.add_patch(Rectangle((tx - h, ty - h), maze.CELL, maze.CELL, color="#cfe8cf", zorder=0))
        ax.text(tx, ty + 0.15, "target", ha="center", fontsize=7, color="#4a7a4a")
        for a, b in maze.WALLS:
            (xa, ya), (xb, yb) = maze.corner_point(a), maze.corner_point(b)
            ax.plot([xa, xb], [ya, yb], color="black", lw=3, solid_capstyle="projecting", zorder=3)

        self.trail, = ax.plot([], [], color="#6fa8dc", lw=1, alpha=0.6, zorder=1)
        self.fov = Wedge((0, 0), TAG_RANGE[1], 0, 1, color="#f6d55c", alpha=0.18, zorder=1)
        ax.add_patch(self.fov)
        self.ghost = Polygon(BODY, fill=False, ls="--", ec="#999", lw=1, zorder=4)
        ax.add_patch(self.ghost)
        self.body = Polygon(BODY, fc="#6fa8dc", ec="#2b5d8a", lw=1, zorder=5)
        self.mount = Polygon(CAMERA_MOUNT, fc="#2b5d8a", zorder=5)
        ax.add_patch(self.body)
        ax.add_patch(self.mount)
        self.heading, = ax.plot([], [], color="#2b5d8a", lw=1.5, zorder=6)
        self.box_patches, self.box_labels, self.tag_lines = {}, {}, {}
        for name, box in sim.boxes.items():
            self.box_patches[name] = ax.add_patch(Polygon(box.polygon(), fc=BOX_COLORS[name], zorder=4))
            self.box_labels[name] = ax.text(0, 0, BOX_LETTERS[name], color="white", fontsize=9,
                                            ha="center", va="center", weight="bold", zorder=6)
            self.tag_lines[name] = [ax.plot([], [], lw=3, zorder=5)[0] for _ in box.tags]
        self.fig.subplots_adjust(left=0.06, right=0.98, top=0.94, bottom=0.14)
        self.info = self.fig.text(0.06, 0.075, "", fontsize=8, family="monospace", va="center")
        self.fig.text(0.06, 0.025, "solid robot = real pose    dashed = where odometry thinks it is    "
                      "green tag = seen", fontsize=7, color="#666")
        self.points = []
        self.draw()

    def draw(self):
        sim, r = self.sim, self.sim.robot
        self.body.set_xy(transform(BODY, r.x, r.y, r.theta))
        self.mount.set_xy(transform(CAMERA_MOUNT, r.x, r.y, r.theta))
        self.heading.set_data([r.x, r.x + 0.12 * math.cos(r.theta)], [r.y, r.y + 0.12 * math.sin(r.theta)])
        o, start = sim.odom(), sim.odom_origin
        c, s = math.cos(start.theta), math.sin(start.theta)
        guess = Pose(start.x + c * o.x - s * o.y, start.y + s * o.x + c * o.y, start.theta + o.theta)
        self.ghost.set_xy(transform(BODY, guess.x, guess.y, guess.theta))
        self.fov.set_center((r.x + CAMERA_X * math.cos(r.theta), r.y + CAMERA_X * math.sin(r.theta)))
        self.fov.set_theta1(math.degrees(r.theta - CAMERA_FOV / 2))
        self.fov.set_theta2(math.degrees(r.theta + CAMERA_FOV / 2))
        self.points.append((r.x, r.y))
        self.trail.set_data(*np.array(self.points).T)

        seen = {d.id for d in sim.last_image}
        for name, box in sim.boxes.items():
            self.box_patches[name].set_xy(box.polygon())
            self.box_labels[name].set_position((box.x, box.y))
            for line, (tag, tx, ty, facing) in zip(self.tag_lines[name], box.faces()):
                along = np.array([-math.sin(facing), math.cos(facing)]) * BOX_SIZE * 0.3
                out = np.array([math.cos(facing), math.sin(facing)]) * 0.008
                ends = np.array([[tx, ty] - along, [tx, ty] + along]) + out
                line.set_data(ends[:, 0], ends[:, 1])
                line.set_color("#2ca02c" if tag in seen else "#bbbbbb")

        status = "STUCK" if sim.stuck else ("pushing" if sim.pushing else "")
        text = f"t = {sim.time:5.1f} s   v = {sim.v:+.2f} m/s   w = {sim.w:+.2f} rad/s   {status}"
        if "block" in sim.boxes:
            text += f"\nblock is {100 * sim.block_error():.1f} cm from the target center"
        self.info.set_text(text)
