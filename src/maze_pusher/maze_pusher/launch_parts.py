"""Pieces both launch files share, so the robot and the simulator use the same camera numbers."""
from launch_ros.actions import Node

from maze_pusher import frames


def camera_transform_node():
    """base_link -> camera, from settings.py (replaces the placeholder in Lab 4's tag_launch.py)."""
    c = frames.camera_transform()
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_camera",
        arguments=[
            "--x", str(c["x"]), "--y", str(c["y"]), "--z", str(c["z"]),
            "--roll", str(c["roll"]), "--pitch", str(c["pitch"]), "--yaw", str(c["yaw"]),
            "--frame-id", "base_link", "--child-frame-id", "camera",
        ],
    )
