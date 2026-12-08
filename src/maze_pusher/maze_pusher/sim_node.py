"""ROS node that stands in for the TurtleBot, its camera, the tag detector, and AMCL.

It runs our 2D simulator in real time and talks on the same topics and TF
frames as the real robot, so the mission node can't tell the difference.

Reads   /cmd_vel
Sends   TF map -> odom and /amcl_pose (like AMCL), TF odom -> base_link (like the wheels),
        /odom, /aruco_markers (tag poses in the camera frame, like ros2_aruco),
        /scan and TF base_link -> base_scan (like the LiDAR), /sim/truth (where things really are, for RViz)
The base_link -> camera transform comes from the launch file, as on the robot.
"""
import math
import signal

import rclpy
from geometry_msgs.msg import Point, Pose as PoseMsg, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ros2_aruco_interfaces.msg import ArucoMarkers
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from maze_pusher import frames, maze, settings
from maze_pusher.geometry import Pose, compose, invert
from maze_pusher.sim.world import BODY, DT, LIDAR_BEAMS, LIDAR_RANGE, LIDAR_RATE, LIDAR_X, MazeSim


def quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class SimNode(Node):
    def __init__(self):
        super().__init__("sim")
        self.declare_parameter("layout", "L1")
        self.declare_parameter("seed", 0)
        # Pretend the robot's clock is this many seconds off from ours. A real
        # TurtleBot stamps TF, odometry, and images with its own clock.
        self.declare_parameter("clock_offset", 0.0)
        self.clock_offset = Duration(seconds=float(self.get_parameter("clock_offset").value))
        layout = self.get_parameter("layout").value
        self.sim = MazeSim(layout, seed=int(self.get_parameter("seed").value))
        self.tf_pub = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tag_pub = self.create_publisher(ArucoMarkers, "/aruco_markers", 10)
        self.truth_pub = self.create_publisher(MarkerArray, "/sim/truth", 10)
        self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(self.transform(self.get_clock().now().to_msg(), "base_link", "base_scan",
                                                    Pose(LIDAR_X, 0.0, 0.0)))
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_timer(DT, self.tick)
        self.create_timer(0.2, self.publish_truth)
        self.create_timer(0.5, self.publish_amcl_pose)
        self.create_timer(1.0 / LIDAR_RATE, self.publish_scan)
        self.get_logger().info(f"simulating layout {layout}")

    def on_cmd(self, msg):
        self.sim.cmd_vel(msg.linear.x, msg.angular.z)

    def transform(self, stamp, parent, child, pose):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = pose.x, pose.y
        q = quaternion(pose.theta)
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = q
        return t

    def tick(self):
        self.sim.step()
        stamp = (self.get_clock().now() + self.clock_offset).to_msg()
        odom = self.sim.odom()
        map_to_odom = compose(self.sim.amcl_pose(), invert(odom))
        self.tf_pub.sendTransform([
            self.transform(stamp, "map", "odom", map_to_odom),
            self.transform(stamp, "odom", "base_link", odom),
        ])
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, "odom", "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = odom.x, odom.y
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = quaternion(odom.theta)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.sim.v, self.sim.w
        self.odom_pub.publish(msg)

        tags = self.sim.camera_tags()
        self.sim.tag_detections()  # the map-frame copies aren't used here; TF does that job
        if tags:
            markers = ArucoMarkers()
            markers.header.stamp, markers.header.frame_id = stamp, "camera"
            for tag in tags:
                position, q = frames.tag_in_camera(tag.forward, tag.left, tag.yaw)
                p = PoseMsg()
                p.position.x, p.position.y, p.position.z = (float(v) for v in position)
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
                markers.marker_ids.append(tag.id)
                markers.poses.append(p)
            self.tag_pub.publish(markers)

    def publish_amcl_pose(self):
        """Like AMCL's /amcl_pose, which the mission waits for before it starts."""
        pose = self.sim.amcl_pose()
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = (self.get_clock().now() + self.clock_offset).to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose.x, pose.y
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = quaternion(pose.theta)
        self.amcl_pub.publish(msg)

    def publish_scan(self):
        msg = LaserScan()
        msg.header.stamp = (self.get_clock().now() + self.clock_offset).to_msg()
        msg.header.frame_id = "base_scan"
        msg.angle_min, msg.angle_increment = 0.0, 2 * math.pi / LIDAR_BEAMS
        msg.angle_max = msg.angle_increment * (LIDAR_BEAMS - 1)
        msg.range_min, msg.range_max = LIDAR_RANGE
        msg.ranges = [float(r) for r in self.sim.last_scan]
        self.scan_pub.publish(msg)

    def publish_truth(self):
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, box in enumerate(self.sim.boxes.values()):
            m = Marker()
            m.header.frame_id, m.header.stamp = "map", stamp
            m.ns, m.id, m.type, m.action = "truth", i, Marker.LINE_STRIP, Marker.ADD
            m.scale.x = 0.01
            m.color.g, m.color.a = 0.6, 1.0
            m.pose.orientation.w = 1.0
            corners = list(box.polygon()) + [box.polygon()[0]]
            for x, y in corners:
                p = maze.grid_to_map(Pose(x, y, 0.0))
                m.points.append(Point(x=p.x, y=p.y, z=0.11))
            array.markers.append(m)
        robot = Marker()
        robot.header.frame_id, robot.header.stamp = "map", stamp
        robot.ns, robot.id, robot.type, robot.action = "truth", 10, Marker.LINE_STRIP, Marker.ADD
        robot.scale.x, robot.color.b, robot.color.a = 0.01, 0.8, 1.0
        robot.pose.orientation.w = 1.0
        r = self.sim.robot
        for x, y in list(BODY) + [BODY[0]]:
            p = maze.grid_to_map(compose(r, Pose(x, y, 0.0)))
            robot.points.append(Point(x=p.x, y=p.y, z=0.02))
        array.markers.append(robot)
        self.truth_pub.publish(array)


def main():
    rclpy.init()
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C mustn't interrupt shutdown
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
