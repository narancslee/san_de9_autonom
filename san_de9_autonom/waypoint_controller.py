"""Waypoint controller for a simulated planar robot."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from san_de9_autonom.navigation import WaypointFollower, parse_waypoints
from san_de9_autonom.avoidance import AvoidingFollower
from san_de9_autonom.sector_navigation import SectorFollower
from san_de9_autonom.world import SCAN_COUNT


class WaypointController(Node):
    """Drive the robot through a list of planar waypoints."""

    def __init__(self):
        super().__init__('waypoint_controller')

        self.declare_parameter('goal_x', 5.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('waypoints', '')
        route = self.get_parameter('waypoints').value
        points = parse_waypoints(route) if route else [
            (self.get_parameter('goal_x').value,
             self.get_parameter('goal_y').value)
        ]
        self.declare_parameter('avoidance', True)
        self.avoidance = self.get_parameter('avoidance').value
        self.declare_parameter('algorithm', 'contour')
        algorithm = self.get_parameter('algorithm').value
        algorithms = {'contour': AvoidingFollower, 'sector': SectorFollower}
        if algorithm not in algorithms:
            raise ValueError(f'Unknown algorithm: {algorithm}')
        self.follower = (algorithms[algorithm](points) if self.avoidance
                         else WaypointFollower(points))
        self.get_logger().info(
            f'Algorithm: {algorithm if self.avoidance else "direct"}')
        self.scan = None
        self.odom = None
        self.last_stamp = None
        self.declare_parameter('mission_timeout', 60.0)
        self.declare_parameter('sensor_timeout', 0.5)
        self.mission_timeout = self.get_parameter('mission_timeout').value
        self.sensor_timeout = self.get_parameter('sensor_timeout').value
        if not all(math.isfinite(v) and v > 0
                   for v in (self.mission_timeout, self.sensor_timeout)):
            raise ValueError('Timeouts must be positive finite seconds')
        self.started_at = time.monotonic()
        self.mission_start = None
        self.last_pair_at = None
        self.terminal_mode = None
        self.mode_publisher = self.create_publisher(String, 'navigation_mode', 10)
        self.goal_publisher = self.create_publisher(MarkerArray, 'waypoint_markers', 10)
        self.scan_subscription = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, 10)

        self.cmd_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_subscription = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        self.watchdog = self.create_timer(
            0.1, self.check_watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Route: {points}')

    def stop(self, mode):
        # Terminal results are latched; late data cannot restart the robot.
        if self.terminal_mode is None:
            self.terminal_mode = mode
            self.get_logger().info(f'Navigation finished: {mode}')
        self.publish_stop(self.terminal_mode)

    def publish_stop(self, mode):
        self.cmd_publisher.publish(Twist())
        self.mode_publisher.publish(String(data=mode))

    def check_watchdog(self):
        """Use a monotonic wall clock even if sensor timestamps stop."""
        if self.terminal_mode is not None:
            self.publish_stop(self.terminal_mode)
            return
        now = time.monotonic()
        if self.last_pair_at is None:
            if now - self.started_at >= 5.0:
                self.stop('sensor_lost')
            else:
                self.publish_stop('waiting')
        elif now - self.last_pair_at >= self.sensor_timeout:
            self.stop('sensor_lost')
        elif now - self.mission_start >= self.mission_timeout:
            self.stop('timed_out')

    def odom_callback(self, msg):
        self.odom = msg
        self.update_command()

    def scan_callback(self, msg):
        self.scan = msg
        self.update_command()

    def update_command(self):
        """Validate a synchronized fresh pair and publish one control update."""
        # The simulator gives each scan and odometry pair the same stamp.
        # Never steer with a scan belonging to a different pose.
        if self.terminal_mode is not None:
            return
        if self.last_pair_at is not None:
            self.check_watchdog()
        if self.terminal_mode is not None:
            return
        msg = self.odom
        if msg is None or self.scan is None:
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        scan_stamp = (self.scan.header.stamp.sec, self.scan.header.stamp.nanosec)
        if stamp != scan_stamp or (self.last_stamp is not None and stamp <= self.last_stamp):
            return
        pose = msg.pose.pose
        q = pose.orientation
        scan = self.scan
        valid = (
            msg.header.frame_id == 'odom' and scan.header.frame_id == 'base_link'
            and all(math.isfinite(v) for v in
                    (pose.position.x, pose.position.y, q.x, q.y, q.z, q.w,
                     scan.angle_min, scan.angle_increment, scan.range_max))
            and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 0.01
            and scan.angle_increment > 0 and scan.range_max > 0
            and len(scan.ranges) == SCAN_COUNT
            and all(r == math.inf or (math.isfinite(r) and 0 <= r <= scan.range_max)
                    for r in scan.ranges)
        )
        if not valid:
            self.stop('sensor_invalid')
            return
        self.last_stamp = stamp
        self.last_pair_at = time.monotonic()
        if self.mission_start is None:
            self.mission_start = self.last_pair_at
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        previous = self.follower.index
        command = Twist()
        if self.avoidance:
            scan = ((self.scan.angle_min+i*self.scan.angle_increment, r)
                    for i, r in enumerate(self.scan.ranges))
            command.linear.x, command.angular.z = self.follower.update_scan(
                pose.position.x, pose.position.y, yaw, scan)
        else:
            command.linear.x, command.angular.z = self.follower.update(
                pose.position.x, pose.position.y, yaw)
        mode = ('reached' if self.follower.index == len(self.follower.points)
                else 'avoid' if getattr(self.follower, 'following', False)
                else 'goal')
        self.mode_publisher.publish(String(data=mode))
        self.publish_goals(msg.header)
        for index in range(previous, self.follower.index):
            self.get_logger().info(f'Waypoint {index + 1} reached')
        if mode == 'reached':
            self.stop('reached')
        else:
            self.cmd_publisher.publish(command)

    def publish_goals(self, header):
        """Publish world-frame waypoint markers coloured by completion state."""
        markers = MarkerArray()
        for i, (x, y) in enumerate(self.follower.points):
            marker = Marker()
            marker.header = header
            marker.ns = 'waypoints'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.26
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.16
            marker.color.r = 0.1 if i < self.follower.index else 1.0
            marker.color.g = 1.0 if i < self.follower.index else 0.8
            marker.color.b = 0.1
            marker.color.a = 1.0
            markers.markers.append(marker)
        self.goal_publisher.publish(markers)


def main(args=None):
    """Run the waypoint controller node."""
    rclpy.init(args=args)
    node = WaypointController()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
