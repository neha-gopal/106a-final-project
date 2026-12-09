"""Run our mission against the simulator, the same way the ROS node runs it on the robot."""
from maze_pusher import maze, motion
from maze_pusher.mission import Mission
from maze_pusher.sim.world import MazeSim

CONTROL_PERIOD = 0.05  # the ROS node runs the mission at 20 Hz too


def make(layout="L1", seed=0):
    sim = MazeSim(layout, seed=seed)
    setup = maze.LAYOUTS[layout]
    mission = Mission(expect_obstacle=setup["obstacle"] is not None, leave=setup.get("leave", False))
    return sim, mission


def run(layout="L1", seed=0, max_time=600.0, on_tick=None):
    """Play one run. on_tick(sim, mission) is called every physics step (for drawing)."""
    sim, mission = make(layout, seed)
    next_control = 0.0
    while sim.time < max_time and not mission.result:
        if sim.time >= next_control:
            next_control += CONTROL_PERIOD
            v, w = mission.update(sim.time, sim.odom(), sim.amcl_pose(), sim.tag_detections(),
                                  motion.rear_gap(sim.lidar_points()))
            sim.cmd_vel(v, w)
        sim.step()
        if on_tick is not None:
            on_tick(sim, mission)
    sim.cmd_vel(0.0, 0.0)
    return sim, mission
