"""ROS 2 transport fault injection and blocked-goal termination checks."""

from contextlib import contextmanager
import math
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from san_de9_autonom.world import SCAN_COUNT, SCAN_MIN, SCAN_STEP


@contextmanager
def process(args):
    with tempfile.TemporaryFile(mode='w+') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            yield proc
        finally:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            log.seek(0)
            output = log.read()
            print(output, flush=True)
            assert proc.returncode == 0
            assert 'Traceback' not in output and '[ERROR]' not in output


def zero(cmd):
    return abs(cmd.linear.x) < 1e-8 and abs(cmd.angular.z) < 1e-8


def check_sensor_fault(fault):
    node = rclpy.create_node('fault_observer')
    commands, modes = [], []
    node.create_subscription(Twist, '/cmd_vel', commands.append, 10)
    node.create_subscription(String, '/navigation_mode', modes.append, 10)
    pub_odom = node.create_publisher(Odometry, '/odom', 10)
    pub_scan = node.create_publisher(LaserScan, '/scan', 10)
    last_stamp = None

    def feed(kind, seconds):
        nonlocal last_stamp
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            stamp = (last_stamp if kind == 'replay'
                     else node.get_clock().now().to_msg())
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'odom'
            odom.pose.pose.orientation.w = 1.0
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = 'base_link'
            scan.angle_min = SCAN_MIN
            scan.angle_increment = SCAN_STEP
            scan.angle_max = SCAN_MIN + (SCAN_COUNT-1)*SCAN_STEP
            scan.range_min = 0.01
            scan.range_max = 6.0
            scan.ranges = [math.inf]*SCAN_COUNT
            if kind == 'invalid':
                scan.ranges[0] = math.nan
            if kind != 'odom_lost':
                pub_odom.publish(odom)
            if kind != 'scan_lost':
                pub_scan.publish(scan)
            if kind != 'replay':
                last_stamp = stamp
            end = time.monotonic()+0.05
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.005)

    try:
        with process(['python3', '-m', 'san_de9_autonom.waypoint_controller',
                      '--ros-args', '-p', 'goal_x:=5.0',
                      '-p', 'sensor_timeout:=0.5']) as proc:
            until = time.monotonic()+4.0
            while time.monotonic() < until and not any(not zero(c) for c in commands):
                feed('healthy', 0.15)
            assert proc.poll() is None
            assert any(c.linear.x > 0.1 for c in commands), 'No movement before fault'
            fault_start = time.monotonic()
            expected = 'sensor_invalid' if fault == 'invalid' else 'sensor_lost'
            while time.monotonic()-fault_start < 1.3:
                feed(fault, 0.10)
                if modes and modes[-1].data == expected and commands and zero(commands[-1]):
                    break
            latency = time.monotonic()-fault_start
            assert modes[-1].data == expected, (fault, modes[-1].data)
            assert zero(commands[-1])
            assert latency < 1.3
            # Verify latching with fresh healthy data, not merely absent input.
            mark = len(commands)
            feed('healthy', 0.8)
            assert len(commands)>mark and all(zero(c) for c in commands[mark:])
            assert modes[-1].data == expected
            print(f'PASS {fault}: {expected}, stop observed within {latency:.3f}s, '
                  'fresh data cannot restart motion', flush=True)
    finally:
        node.destroy_node()


def check_blocked_goal(algorithm):
    node = rclpy.create_node('timeout_observer')
    commands, modes, odom = [], [], []
    node.create_subscription(Twist, '/cmd_vel', commands.append, 10)
    node.create_subscription(String, '/navigation_mode', modes.append, 10)
    node.create_subscription(Odometry, '/odom', odom.append, 10)
    try:
        with process(['ros2', 'launch', 'san_de9_autonom', 'autonomous_demo.launch.py',
                      'world:=blocked_goal', 'goal_x:=2.6', 'algorithm:='+algorithm,
                      'mission_timeout:=5.0']) as proc:
            until = time.monotonic()+12
            while time.monotonic()<until:
                rclpy.spin_once(node, timeout_sec=0.05)
                assert proc.poll() is None
                if modes and modes[-1].data=='timed_out' and commands and zero(commands[-1]):
                    break
            assert modes and modes[-1].data=='timed_out'
            assert 'reached' not in {m.data for m in modes}
            assert any(c.linear.x>0.1 for c in commands)
            until = time.monotonic()+1
            mark = len(commands)
            while time.monotonic()<until:
                rclpy.spin_once(node, timeout_sec=0.05)
            assert len(commands)>mark and all(zero(c) for c in commands[mark:])
            assert odom and zero(odom[-1].twist.twist)
            assert modes[-1].data=='timed_out'
            print(f'PASS blocked_goal_{algorithm}: timed_out, zero commands and odometry', flush=True)
    finally:
        node.destroy_node()


if __name__ == '__main__':
    rclpy.init()
    try:
        for fault in ('scan_lost', 'odom_lost', 'replay', 'invalid'):
            check_sensor_fault(fault)
        for algorithm in ('contour', 'sector'):
            check_blocked_goal(algorithm)
    finally:
        rclpy.try_shutdown()
