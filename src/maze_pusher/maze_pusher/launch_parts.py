"""Launch pieces shared by robot.launch.py and sim.launch.py."""
from launch_ros.actions import Node

from maze_pusher import frames


def camera_transform_node():
    """Static base_link -> camera transform, numbers from settings.py."""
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
