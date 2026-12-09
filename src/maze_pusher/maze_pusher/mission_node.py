"""ROS node that runs our mission, on the real TurtleBot or against the simulator node.

    ros2 run maze_pusher mission --ros-args -p layout:=L1
    ros2 run maze_pusher mission --ros-args -p mode:=measure   # just print box estimates
    ros2 run maze_pusher mission --ros-args -p layout:=L1 -p localization:=slam   # SLAM, not AMCL

Reads   TF odom -> base_link (wheel odometry), TF map -> odom (AMCL's or SLAM's
        newest correction to the odometry), /aruco_markers (the tag detector,
        poses in the camera frame), /scan (the LiDAR, to stop a back-up before
        a wall), /amcl_pose (only with AMCL, to confirm it took our start pose)
Sends   /cmd_vel, /initialpose (only with AMCL, seeds it at the start cell),
        /request_nomotion_update (only with AMCL, after each turn: update from a still scan),
        /maze_pusher/markers (maze, box estimates, and plan for RViz)
Saves   one CSV per run in log_dir (default ~/maze_pusher_logs)

localization must match robot.launch.py's: amcl (the default), slam, or cartographer.

Safeguards for the real robot, which the plain-Python mission can't see:
- Don't start until the robot knows where it is on the grid. With AMCL, wait
  until it reports a pose at the start cell (keep re-sending it). With either
  SLAM, the map starts where the robot starts, so stand still a moment on the
  start cross and put the grid there.
- Time each tag sighting by when it arrived here, not by the robot's clock,
  which can be off from this computer's by seconds or hours.
- Stop if odometry stops updating (a Wi-Fi drop or a crashed driver), instead
  of steering by an old position. Do the same if localization stops updating
  (usually because /scan stopped).
- Put the robot on the map with localization's newest map -> odom correction
  applied to odometry. Asking TF for map -> base_link instead would be about a
  second late: AMCL stamps each correction 1 s ahead (transform_tolerance), and
  TF answers at the newest odometry time, which picks the correction AMCL made
  a second earlier.
- Ctrl-C, closing the terminal, or a crash all send a stop and save the log.
"""
import csv
import math
import os
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros2_aruco_interfaces.msg import ArucoMarkers
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from maze_pusher import box_estimator, frames, maze, motion, settings
from maze_pusher.box_estimator import TagDetection
from maze_pusher.geometry import Pose, compose
from maze_pusher.mission import NEXT_CELL_VISIBLE, TAGS, Mission

CONTROL_PERIOD = 0.05


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission")
        self.declare_parameter("layout", "L1")
        self.declare_parameter("mode", "run")          # "run" or "measure"
        self.declare_parameter("log_dir", "~/maze_pusher_logs")
        self.declare_parameter("localization", "amcl")  # amcl, slam, or cartographer, as in robot.launch.py
        self.layout = self.get_parameter("layout").value
        if self.layout not in maze.LAYOUTS:
            raise ValueError(f"unknown layout {self.layout!r}; use one of {', '.join(maze.LAYOUTS)}")
        self.mode = self.get_parameter("mode").value
        self.log_dir = os.path.expanduser(self.get_parameter("log_dir").value)
        self.localization = self.get_parameter("localization").value
        if self.localization not in ("amcl", "slam", "cartographer"):
            raise ValueError(f"unknown localization {self.localization!r}; use amcl, slam, or cartographer")
        self.slam = self.localization != "amcl"  # both SLAMs start their map where the robot starts
        has_obstacle = maze.LAYOUTS[self.layout]["obstacle"] is not None
        leave = maze.LAYOUTS[self.layout].get("leave", False)  # L5: walk out of the maze at the end
        self.mission = Mission(expect_obstacle=has_obstacle, leave=leave)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/maze_pusher/markers", 10)
        self.create_subscription(ArucoMarkers, "/aruco_markers", self.on_markers, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl_pose, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.still_scan = self.create_client(Empty, "/request_nomotion_update")
        self.warned_still_scan = False

        self.t0 = self.get_clock().now()
        self.pending = []           # (arrival time, marker message) waiting for their TF
        self.measured = []          # detections, for measure mode
        self.events_shown = 0
        self.finished = False
        self.localized = False      # True once the grid is placed (SLAM) or AMCL took the start pose
        self.slam_since = None      # when SLAM's first map pose arrived
        self.last_odom_stamp = None
        self.last_odom_change = 0.0
        self.last_map_stamp = None
        self.last_map_change = 0.0
        self.rear_gap, self.rear_gap_time = math.inf, -math.inf  # from the latest LiDAR scan
        self.next_print = 2.0
        self.create_timer(CONTROL_PERIOD, self.tick)
        self.create_timer(0.5, self.publish_markers)
        self.create_timer(0.5, self.seed_amcl)
        self.get_logger().info(f"mission node: layout {self.layout}, mode {self.mode}, localization {self.localization}")
        check = "reads the next cell" if NEXT_CELL_VISIBLE else "can't read the next cell, so it won't walk into unseen cells"
        self.get_logger().info(f"TAG_MIN_X = {settings.TAG_MIN_X:.3f} m: the camera {check}")

    # ---- Inputs ----

    def seconds(self, stamp=None):
        now = self.get_clock().now() if stamp is None else Time.from_msg(stamp)
        return (now - self.t0).nanoseconds * 1e-9

    def on_markers(self, msg):
        self.pending.append((self.seconds(), msg))

    def on_scan(self, msg):
        """Find how far the nearest wall is behind the robot's back (motion.rear_gap).

        Each reading is a distance r at an angle a in the LiDAR's frame. TF says
        where the LiDAR sits on the robot, so the point in base_link is the
        LiDAR's position plus r in direction (LiDAR yaw + a).
        """
        try:
            tf = self.lookup("base_link", msg.header.frame_id).transform
        except TransformException:
            return
        q = tf.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        points = []
        for i, r in enumerate(msg.ranges):
            if msg.range_min <= r <= msg.range_max:  # 0, inf, and NaN mean "no reading"
                a = yaw + msg.angle_min + i * msg.angle_increment
                points.append((tf.translation.x + r * math.cos(a), tf.translation.y + r * math.sin(a)))
        self.rear_gap, self.rear_gap_time = motion.rear_gap(points), self.seconds()

    def lookup(self, parent, child, stamp=None):
        when = Time() if stamp is None else Time.from_msg(stamp)
        return self.tf_buffer.lookup_transform(parent, child, when)

    def pose(self, parent, child="base_link"):
        """The child frame's newest pose in the parent frame, and its stamp (None, None if not ready)."""
        try:
            tf = self.lookup(parent, child)
        except TransformException:
            return None, None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return Pose(t.x, t.y, yaw), (tf.header.stamp.sec, tf.header.stamp.nanosec)

    def new_detections(self):
        """Move waiting tag messages into the map frame.

        Where the camera was, in the odom frame, comes from TF at the image's
        own stamp (robot clock, same as the robot's TF, so they match). Then
        localization's newest correction moves it onto the map, the same one
        the robot's own map pose uses. When the sighting happened, for the
        mission's "is it fresh?" checks, is when it arrived here (our clock).
        """
        correction, _ = self.pose("map", "odom")
        out, keep = [], []
        for arrived, msg in self.pending:
            try:
                tf = self.lookup("odom", msg.header.frame_id, msg.header.stamp).transform
            except TransformException:
                tf = None
            if tf is None or correction is None:
                if self.seconds() - arrived < 1.0:
                    keep.append((arrived, msg))  # TF may not have caught up yet
                continue
            translation = (tf.translation.x, tf.translation.y, tf.translation.z)
            rotation = (tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w)
            for tag_id, p in zip(msg.marker_ids, msg.poses):
                position = (p.position.x, p.position.y, p.position.z)
                quaternion = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                if not all(math.isfinite(v) for v in position + quaternion):
                    continue  # the detector can return NaN for a bad tag
                x, y, yaw = frames.tag_on_floor(translation, rotation, position, quaternion)  # odom frame
                tag = compose(correction, Pose(x, y, yaw))                                    # map frame
                out.append(TagDetection(int(tag_id), tag.x, tag.y, tag.theta, arrived))
        self.pending = keep
        return out

    def start_pose(self):
        return maze.grid_to_map(Pose(*maze.cell_center(maze.START), 0.0))

    def on_amcl_pose(self, msg):
        """AMCL took our start pose once it reports a pose within 10 cm and 10 degrees of it."""
        if self.slam:
            return
        start, p = self.start_pose(), msg.pose.pose
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        close = math.hypot(p.position.x - start.x, p.position.y - start.y) < 0.10
        if close and abs(math.remainder(yaw - start.theta, 2 * math.pi)) < math.radians(10):
            if not self.localized:
                self.get_logger().info("AMCL accepted the start pose")
            self.localized = True

    def seed_amcl(self):
        """Tell AMCL the robot starts at the center of the start cell, facing east (as Lab 4 did).

        Keep sending it every 0.5 s until AMCL confirms, because a message sent
        before AMCL is ready is simply lost.
        """
        if self.localized or self.slam:
            return
        start = self.start_pose()
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = start.x, start.y
        msg.pose.pose.orientation.z = math.sin(start.theta / 2)
        msg.pose.pose.orientation.w = math.cos(start.theta / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.01
        self.pose_pub.publish(msg)

    def place_grid(self, t, map_pose):
        """With SLAM, put the grid where the robot stands once SLAM has settled.

        SLAM starts its map wherever the robot is, so the map isn't on our grid
        until we say where the robot started: on the start cross, facing east
        (maze.place_grid_at_start). Wait SLAM_SETTLE seconds first, so TF is
        flowing and the robot has stopped moving.
        """
        if self.slam_since is None:
            self.slam_since = t
            self.get_logger().info("SLAM is up; keep the robot still on the start cross")
        if t - self.slam_since < settings.SLAM_SETTLE:
            return
        maze.place_grid_at_start(map_pose)
        self.localized = True
        self.get_logger().info(f"grid placed: start cell {maze.START} is at ({map_pose.x:.2f}, {map_pose.y:.2f}) m, "
                               f"{math.degrees(map_pose.theta):.1f} deg in SLAM's map")

    # ---- Control loop ----

    def tick(self):
        t = self.seconds()
        detections = self.new_detections()
        (odom, odom_stamp), (correction, map_stamp) = self.pose("odom"), self.pose("map", "odom")
        map_pose = compose(correction, odom) if odom is not None and correction is not None else None
        if self.slam and not self.localized and map_pose is not None:
            self.place_grid(t, map_pose)
        if self.mode == "measure":
            self.measure(t, detections, map_pose)
            return
        if self.finished:
            return
        if odom_stamp != self.last_odom_stamp:
            self.last_odom_stamp, self.last_odom_change = odom_stamp, t
        if map_stamp != self.last_map_stamp:
            self.last_map_stamp, self.last_map_change = map_stamp, t
        log = self.get_logger()
        if odom is None or map_pose is None:
            log.info("waiting for TF odom -> base_link and map -> odom", throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())
            return
        if not self.localized:
            if not self.slam:
                log.info("waiting for AMCL to accept the start pose (is AMCL up and /scan publishing?)",
                         throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())
            return
        if t - self.last_odom_change > settings.ODOM_TIMEOUT:
            log.warning("odometry stopped updating; stopped until it comes back", throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())
            return
        if t - self.last_map_change > settings.MAP_TIMEOUT:
            log.warning("localization stopped updating (is /scan publishing?); stopped until it comes back",
                        throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())
            return
        rear_gap = self.rear_gap if t - self.rear_gap_time < 1.0 else math.inf  # an old scan says nothing
        v, w = self.mission.update(t, odom, map_pose, detections, rear_gap)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)
        if self.mission.want_still_scan:
            self.mission.want_still_scan = False
            self.ask_still_scan()
        for when, text in self.mission.events[self.events_shown:]:
            self.get_logger().info(f"[{when:6.1f} s] {text}")
        self.events_shown = len(self.mission.events)
        if self.mission.result:
            self.finished = True
            self.cmd_pub.publish(Twist())
            self.save_log()

    def ask_still_scan(self):
        """After a turn, ask AMCL for one update from the scan of the robot standing still.

        AMCL only updates after the robot drives 2 cm or turns 1 degree, so
        without this its newest pose comes from the end of the turn, when the
        scan was smeared. The simulator has no such service, so it's skipped there.
        """
        if self.slam:
            return
        if self.still_scan.service_is_ready():
            self.still_scan.call_async(Empty.Request())
        elif not self.warned_still_scan:
            self.warned_still_scan = True
            self.get_logger().warning("no /request_nomotion_update service: fine in the simulator, "
                                      "but on the robot it means AMCL isn't up")

    def measure(self, t, detections, map_pose):
        """Session 1 helper: print the robot's position and each box's estimate every 2 seconds."""
        if self.slam and not self.localized:
            self.get_logger().info("waiting for SLAM to place the grid (is /scan publishing?)", throttle_duration_sec=2.0)
            return  # until then, cells would be wrong
        self.measured = [d for d in self.measured + detections if d.stamp > t - 2.0]
        if t < self.next_print:
            return
        self.next_print = t + 2.0
        if map_pose is not None:
            g = maze.map_to_grid(map_pose)
            self.get_logger().info(f"robot: ({100 * g.x:.1f}, {100 * g.y:.1f}) cm, cell {maze.cell_of(g.x, g.y)}, "
                                   f"heading {math.degrees(g.theta):+.1f} deg")
        for name, tag in TAGS.items():
            e = box_estimator.estimate(self.measured, tag)
            if e is None:
                self.get_logger().info(f"{name} (tag {tag}): not seen")
            else:
                self.get_logger().info(
                    f"{name} (tag {tag}): center ({100 * e.x:.1f}, {100 * e.y:.1f}) cm, cell {e.cell}, "
                    f"rotation {math.degrees(e.psi):+.1f} deg, from {e.count} detections")

    def save_log(self):
        os.makedirs(self.log_dir, exist_ok=True)
        path = os.path.join(self.log_dir, f"{self.layout}_{time.strftime('%Y%m%d-%H%M%S')}.csv")
        rows = self.mission.log
        fields = list(rows[0].keys()) if rows else ["time"]
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
            f.write(f"# {self.mission.summary()}\n")
        self.get_logger().info(f"result: {self.mission.summary()}  log: {path}")

    # ---- RViz ----

    def publish_markers(self):
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def marker(mid, kind, rgba, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp = "map", stamp
            m.ns, m.id, m.type, m.action = "maze_pusher", mid, kind, Marker.ADD
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            m.scale.x, m.scale.y, m.scale.z = scale
            m.pose.orientation.w = 1.0
            return m

        def point(x, y, z=0.0):
            from geometry_msgs.msg import Point
            p = maze.grid_to_map(Pose(x, y, 0.0))
            return Point(x=p.x, y=p.y, z=z)

        walls = marker(0, Marker.LINE_LIST, (0.1, 0.1, 0.1, 1.0), (0.02, 0.0, 0.0))
        for a, b in maze.WALLS:
            walls.points += [point(*maze.corner_point(a), 0.05), point(*maze.corner_point(b), 0.05)]
        array.markers.append(walls)

        target = marker(1, Marker.CUBE, (0.3, 0.8, 0.3, 0.4), (maze.CELL, maze.CELL, 0.005))
        target.pose.position = point(*maze.cell_center(maze.TARGET))
        array.markers.append(target)

        colors = {"block": (0.2, 0.2, 0.2, 0.7), "obstacle": (0.9, 0.5, 0.2, 0.7)}
        for i, name in enumerate(("block", "obstacle")):
            e = self.mission.estimates.get(name)
            m = marker(2 + i, Marker.CUBE, colors[name], (settings.BOX_SIZE, settings.BOX_SIZE, 0.1))
            if e is None:
                m.action = Marker.DELETE
            else:
                m.pose.position = point(e.x, e.y, 0.05)
                yaw = maze.grid_to_map(Pose(e.x, e.y, e.psi)).theta
                m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            array.markers.append(m)

        path = marker(4, Marker.LINE_STRIP, (0.2, 0.4, 1.0, 0.9), (0.02, 0.0, 0.0))
        cell = self.mission.plan_start
        path.points.append(point(*maze.cell_center(cell), 0.02))
        for move in self.mission.plan or []:
            cell = maze.neighbor(cell, move.direction)
            path.points.append(point(*maze.cell_center(cell), 0.02))
        if len(path.points) < 2:
            path.action = Marker.DELETE
        array.markers.append(path)

        text = marker(5, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.08))
        text.pose.position = point(maze.CELL * (maze.SIZE - 1) / 2, maze.CELL * maze.SIZE, 0.2)
        text.text = f"{self.layout}: {self.mission.state}  pushes {self.mission.pushes}"
        array.markers.append(text)
        self.marker_pub.publish(array)


def stop_signal(signum, frame):
    raise KeyboardInterrupt


def main():
    # Handle Ctrl-C ourselves. With rclpy's own handler, ROS shuts down before
    # we can send the stop command below. Closing the terminal (SIGHUP) or a
    # kill (SIGTERM) gets the same treatment as Ctrl-C.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGHUP, stop_signal)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("stopped")
    finally:
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(s, signal.SIG_IGN)  # a second Ctrl-C must not cut the stop short
        for _ in range(3):
            node.cmd_pub.publish(Twist())  # never leave the robot driving
            time.sleep(0.05)
        node.cmd_pub.wait_for_all_acked(Duration(seconds=1.0))  # make sure the stop arrived
        if node.mode == "run" and not node.finished:
            node.mission.result = node.mission.result or "STOPPED"
            node.save_log()  # every run counts, so keep the log of a stopped one too
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
