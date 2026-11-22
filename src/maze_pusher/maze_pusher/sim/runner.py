"""Run our mission against the simulator, the same way the ROS node runs it on the robot."""
from maze_pusher import maze
from maze_pusher.mission import Mission
from maze_pusher.sim.world import MazeSim

CONTROL_PERIOD = 0.05  # the ROS node runs the mission at 20 Hz too
NUDGE_CELL = (3, 1)    # plan Section 9: slide the block one cell east during L2


def make(layout="L1", seed=0):
    sim = MazeSim(layout, seed=seed)
    mission = Mission(expect_obstacle=maze.LAYOUTS[layout]["obstacle"] is not None)
    return sim, mission


def run(layout="L1", seed=0, nudge=False, max_time=600.0, on_tick=None):
    """Play one run. on_tick(sim, mission) is called every physics step (for drawing)."""
    sim, mission = make(layout, seed)
    nudged = False
    next_control = 0.0
    while sim.time < max_time and not mission.result:
        if sim.time >= next_control:
            next_control += CONTROL_PERIOD
            v, w = mission.update(sim.time, sim.odom(), sim.amcl_pose(), sim.tag_detections())
            sim.cmd_vel(v, w)
        sim.step()
        if nudge and not nudged and mission.pushes == 1 and mission.state == "CHECK":
            sim.place_box("block", *maze.cell_center(NUDGE_CELL))
            nudged = True
        if on_tick is not None:
            on_tick(sim, mission)
    sim.cmd_vel(0.0, 0.0)
    return sim, mission
