"""The camera and tag rotations agree with each other (no ROS needed)."""
import math

import numpy as np

from maze_pusher import frames, settings


def map_from_camera(robot_x, robot_y, robot_yaw):
    """The map <- camera transform for a robot pose, built the way TF chains it."""
    c = frames.camera_transform()
    r_base = frames.rpy_to_matrix(0, 0, robot_yaw)
    r_cam = frames.rpy_to_matrix(c["roll"], c["pitch"], c["yaw"])
    t = np.array([robot_x, robot_y, 0.0]) + r_base @ np.array([c["x"], c["y"], c["z"]])
    return t, frames.matrix_to_quaternion(r_base @ r_cam)


def test_quaternion_round_trip():
    for roll, pitch, yaw in [(0.1, -0.4, 2.0), (-1.6, 0.0, -1.57), (3.0, 0.2, -2.9)]:
        m = frames.rpy_to_matrix(roll, pitch, yaw)
        assert np.allclose(frames.quaternion_to_matrix(*frames.matrix_to_quaternion(m)), m)


def test_tag_straight_ahead_is_on_the_optical_axis():
    pos, _ = frames.tag_in_camera(settings.CAMERA_X + 0.5, 0.0, math.pi)
    assert np.allclose(pos, [0, 0, 0.5])


def test_tag_comes_back_to_where_it_was():
    for tilt in (0.0, 12.0):
        settings.CAMERA_TILT_DEG = tilt
        try:
            robot = (0.8, 0.4, math.radians(80))
            forward, left, yaw = 0.6, -0.1, math.radians(170)
            pos, quat = frames.tag_in_camera(forward, left, yaw)
            x, y, tag_yaw = frames.tag_on_floor(*map_from_camera(*robot), pos, quat)
            c, s = math.cos(robot[2]), math.sin(robot[2])
            assert math.isclose(x, robot[0] + c * forward - s * left, abs_tol=1e-9)
            assert math.isclose(y, robot[1] + s * forward + c * left, abs_tol=1e-9)
            assert math.isclose(math.cos(tag_yaw - (robot[2] + yaw)), 1.0, abs_tol=1e-9)
        finally:
            settings.CAMERA_TILT_DEG = 0.0
