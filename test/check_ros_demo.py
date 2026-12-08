"""Run after colcon build and sourcing the installed package."""

import math
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def check_route(arguments, points):
    node = rclpy.create_node('route_observer')
    samples = []
    commands = []
    node.create_subscription(Odometry, '/odom', samples.append, 10)
    node.create_subscription(Twist, '/cmd_vel', commands.append, 10)
    with tempfile.TemporaryFile(mode='w+') as log:
        proc = subprocess.Popen(
            ['ros2', 'launch', 'san_de9_autonom',
             'autonomous_demo.launch.py', *arguments],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            index = 0
            read = 0
            stopped = None
            deadline = time.monotonic() + 38
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if proc.poll() is not None:
                    raise RuntimeError('Launch exited before reaching the goal')
                while read < len(samples):
                    msg = samples[read]
                    read += 1
                    p = msg.pose.pose.position
                    if index < len(points):
                        gx, gy = points[index]
                        if math.hypot(p.x - gx, p.y - gy) <= 0.050001:
                            index += 1
                    twist = msg.twist.twist
                    if (index == len(points)
                            and math.hypot(p.x - points[-1][0],
                                           p.y - points[-1][1]) <= 0.050001
                            and abs(twist.linear.x) < 1e-8
                            and abs(twist.angular.z) < 1e-8):
                        stopped = stopped or time.monotonic()
                    else:
                        stopped = None
                if stopped is not None and time.monotonic() - stopped >= 1:
                    break
            assert index == len(points), (index, points)
            assert stopped is not None and time.monotonic() - stopped >= 1
            assert commands and len(samples) > 10
            assert max(abs(c.linear.x) for c in commands) <= 1.000001
            assert max(abs(c.angular.z) for c in commands) <= 1.500001
            assert abs(commands[-1].linear.x) < 1e-8
            assert abs(commands[-1].angular.z) < 1e-8
            if len(points) > 1 or points[0][0] < 0:
                assert any(abs(c.angular.z) > 0.1 for c in commands)
            for msg in samples:
                q = msg.pose.pose.orientation
                assert abs(q.z*q.z + q.w*q.w - 1.0) < 1e-6
            p = samples[-1].pose.pose.position
            error = math.hypot(p.x - points[-1][0], p.y - points[-1][1])
            print(f'PASS {points}: {index} waypoints, '
                  f'final=({p.x:.3f}, {p.y:.3f}), error={error:.4f} m, '
                  f'{len(samples)} odometry messages', flush=True)
        finally:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            node.destroy_node()
            log.seek(0)
            output = log.read()
            print(output, flush=True)
        assert proc.returncode == 0
        assert 'Traceback' not in output and '[ERROR]' not in output
        for i in range(len(points)):
            assert f'Waypoint {i+1} reached' in output


if __name__ == '__main__':
    rclpy.init()
    try:
        check_route([], [(5.0, 0.0)])
        check_route(['goal_x:=-1.0'], [(-1.0, 0.0)])
        check_route(['waypoints:=1,0;1,1;0,1;0,0'],
                    [(1, 0), (1, 1), (0, 1), (0, 0)])
    finally:
        rclpy.try_shutdown()
