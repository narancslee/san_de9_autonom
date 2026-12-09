"""Planar differential-drive robot simulator for ROS 2."""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from san_de9_autonom.navigation import integrate_pose
from san_de9_autonom.world import (
    ROBOT_RADIUS, SCAN_COUNT, SCAN_MAX_RANGE, SCAN_MIN, SCAN_STEP,
    WORLDS, motion_blocked, scan_ranges,
)


class RobotSimulator(Node):
    """Simulate planar unicycle kinematics."""

    UPDATE_PERIOD = 0.1
    COMMAND_TIMEOUT = 1.0

    def __init__(self):
        super().__init__('robot_simulator')

        self.declare_parameter('world', 'clear')
        world = self.get_parameter('world').value
        if world not in WORLDS:
            raise ValueError(f'Unknown world: {world}')
        self.obstacles = WORLDS[world]
        self.scan_publisher = self.create_publisher(LaserScan, 'scan', 10)
        self.path_publisher = self.create_publisher(Path, 'trajectory', 10)
        self.marker_publisher = self.create_publisher(MarkerArray, 'obstacles', 10)
        self.guard_publisher = self.create_publisher(Bool, 'collision_blocked', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.velocity = 0.0
        self.angular = 0.0
        self.last_command_time = self.get_clock().now()

        self.odom_publisher = self.create_publisher(
            Odometry,
            'odom',
            10,
        )

        self.cmd_subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10,
        )

        self.timer = self.create_timer(
            self.UPDATE_PERIOD,
            self.update_robot,
        )

    def cmd_vel_callback(self, msg):
        """Store the latest commanded velocity."""
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.velocity = self.angular = 0.0
            return
        self.velocity = max(-1.0, min(1.0, msg.linear.x))
        self.angular = max(-1.5, min(1.5, msg.angular.z))
        self.last_command_time = self.get_clock().now()

    def update_robot(self):
        """Update robot position and publish odometry."""
        now = self.get_clock().now()

        command_age = (
            now - self.last_command_time
        ).nanoseconds / 1e9

        if command_age > self.COMMAND_TIMEOUT:
            self.velocity = self.angular = 0.0

        # Conservative swept-footprint guard: the centre cannot travel
        # farther than its available clearance during this time step.
        blocked = motion_blocked(self.x, self.y, self.velocity,
                                 self.UPDATE_PERIOD, self.obstacles)
        if blocked:
            self.velocity = 0.0
        self.guard_publisher.publish(Bool(data=blocked))
        self.x, self.y, self.yaw = integrate_pose(
            self.x, self.y, self.yaw, self.velocity, self.angular, self.UPDATE_PERIOD
        )

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        odom.twist.twist.linear.x = self.velocity
        odom.twist.twist.angular.z = self.angular

        self.odom_publisher.publish(odom)
        self.publish_sensor_and_visuals(odom)

    def publish_sensor_and_visuals(self, odom):
        """Publish range, TF and display data derived from the same pose."""
        stamp = odom.header.stamp
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'base_link'
        scan.angle_min = SCAN_MIN
        scan.angle_increment = SCAN_STEP
        scan.angle_max = SCAN_MIN + (SCAN_COUNT-1)*SCAN_STEP
        scan.range_min = 0.01
        scan.range_max = SCAN_MAX_RANGE
        scan.scan_time = self.UPDATE_PERIOD
        scan.ranges = scan_ranges(self.x, self.y, self.yaw, self.obstacles)
        self.scan_publisher.publish(scan)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf)

        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose
        self.path.header.stamp = stamp
        if not self.path.poses or math.hypot(
                self.x-self.path.poses[-1].pose.position.x,
                self.y-self.path.poses[-1].pose.position.y) >= 0.015:
            self.path.poses.append(pose)
            self.path.poses = self.path.poses[-2000:]
        self.path_publisher.publish(self.path)

        markers = MarkerArray()
        for i, (x, y, radius) in enumerate(self.obstacles):
            marker = Marker()
            marker.header = odom.header
            marker.ns = 'obstacles'
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = radius*2
            marker.scale.z = 0.3
            marker.color.r = 0.85
            marker.color.g = 0.25
            marker.color.b = 0.15
            marker.color.a = 0.9
            markers.markers.append(marker)
        robot = Marker()
        robot.header.stamp = stamp
        robot.header.frame_id = 'base_link'
        robot.ns = 'robot'
        robot.id = 0
        robot.type = Marker.CYLINDER
        robot.action = Marker.ADD
        robot.pose.position.z = 0.10
        robot.pose.orientation.w = 1.0
        robot.scale.x = robot.scale.y = ROBOT_RADIUS*2
        robot.scale.z = 0.2
        robot.color.b = 0.9
        robot.color.g = 0.4
        robot.color.a = 1.0
        markers.markers.append(robot)
        self.marker_publisher.publish(markers)


def main(args=None):
    """Run the robot simulator node."""
    rclpy.init(args=args)
    node = RobotSimulator()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
