"""3D rotations for the camera and the tags (the only place we need them).

The camera frame is an optical frame: z points out of the lens, x right, y
down. A tag frame (from OpenCV) has z pointing out of the tag toward the
camera, x to the right along the tag, and y up along the tag.
"""
import math

import numpy as np

from maze_pusher import settings


def rpy_to_matrix(roll, pitch, yaw):
    """Rotation from roll, pitch, yaw (the order static_transform_publisher uses)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def quaternion_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quaternion(m):
    """(x, y, z, w) for a rotation matrix."""
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2 * math.sqrt(trace + 1)
        return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
    q = [0.0, 0.0, 0.0, (m[k, j] - m[j, k]) / s]
    q[i] = s / 4
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    return tuple(q)


def camera_transform():
    """base_link -> camera, the same numbers the launch files give static_transform_publisher."""
    tilt = math.radians(settings.CAMERA_TILT_DEG)
    return {"x": settings.CAMERA_X, "y": 0.0, "z": settings.CAMERA_Z,
            "roll": -(math.pi / 2 + tilt), "pitch": 0.0, "yaw": -math.pi / 2}


def _camera_pose():
    c = camera_transform()
    return np.array([c["x"], c["y"], c["z"]]), rpy_to_matrix(c["roll"], c["pitch"], c["yaw"])


def tag_in_camera(forward, left, yaw):
    """Camera-frame position and quaternion of an upright tag at camera height.

    forward, left: the tag center relative to base_link. yaw: the direction
    the tag faces, relative to the robot's heading.
    """
    cam_t, cam_r = _camera_pose()
    p_base = np.array([forward, left, cam_t[2]])
    n = np.array([math.cos(yaw), math.sin(yaw), 0.0])     # tag z: out of the tag
    up = np.array([0.0, 0.0, 1.0])                         # tag y: up
    r_base_tag = np.column_stack([np.cross(up, n), up, n])
    position = cam_r.T @ (p_base - cam_t)
    return position, matrix_to_quaternion(cam_r.T @ r_base_tag)


def tag_on_floor(translation, rotation, tag_position, tag_quaternion):
    """Move a camera-frame tag into a floor frame (odom or map) and flatten it: (x, y, yaw).

    translation and rotation (x, y, z, w) are that frame's <- camera transform from TF.
    yaw is the direction the tag's z axis points, projected onto the floor.
    """
    r = quaternion_to_matrix(*rotation)
    p = r @ np.asarray(tag_position) + np.asarray(translation)
    z_axis = r @ quaternion_to_matrix(*tag_quaternion)[:, 2]
    return float(p[0]), float(p[1]), math.atan2(z_axis[1], z_axis[0])
