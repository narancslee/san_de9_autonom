"""Integration check for range-driven navigation and simulator guard."""

import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from san_de9_autonom.world import SCAN_COUNT, WORLDS, clearance


def check(world, goal, avoidance=True, algorithm="contour", label=None):
    label = label or (world if avoidance else "baseline")
    node = rclpy.create_node('obstacle_observer')
    received = {key: [] for key in ('odom', 'cmd_vel', 'scan',
                                   'navigation_mode', 'collision_blocked',
                                   'trajectory', 'tf', 'obstacles', 'waypoint_markers')}
    types = (Odometry, Twist, LaserScan, String, Bool, RosPath, TFMessage,
             MarkerArray, MarkerArray)
    for topic, cls in zip(received, types):
        node.create_subscription(cls, '/'+topic, received[topic].append, 10)
    with tempfile.TemporaryFile(mode='w+') as log:
        proc = subprocess.Popen(
            ['ros2', 'launch', 'san_de9_autonom', 'autonomous_demo.launch.py',
             'world:='+world, 'goal_x:='+str(goal),
             'avoidance:='+str(avoidance).lower(), 'algorithm:='+algorithm,
             'start_delay:=3.0'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            stopped = None
            deadline = time.monotonic()+35
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                assert proc.poll() is None, 'Launch exited'
                if not received['odom'] or not received['navigation_mode']:
                    continue
                last = received['odom'][-1]
                pos, vel = last.pose.pose.position, last.twist.twist
                quiet = abs(vel.linear.x)<1e-8 and abs(vel.angular.z)<1e-8
                completed = (received['navigation_mode'][-1].data == 'reached'
                             if avoidance else
                             any(g.data for g in received['collision_blocked']))
                if quiet and completed:
                    stopped = stopped or time.monotonic()
                else:
                    stopped = None
                if stopped is not None and time.monotonic()-stopped >= 1:
                    break
            assert stopped is not None and time.monotonic()-stopped >= 1, label
            for key, messages in received.items():
                assert messages, key
            odom = received['odom']
            xy = [(m.pose.pose.position.x, m.pose.pose.position.y) for m in odom]
            # A late DDS discovery would otherwise silently truncate the path.
            stamps = [m.header.stamp.sec + m.header.stamp.nanosec/1e9 for m in odom]
            assert math.hypot(*xy[0]) <= 0.01, 'Odometry recording missed the start'
            assert all(0 < b-a <= 0.25 for a,b in zip(stamps, stamps[1:])), (
                'Odometry recording has a gap')
            error = math.hypot(xy[-1][0]-goal, xy[-1][1])
            minimum = min(clearance(x, y, WORLDS[world]) for x,y in xy)
            length = sum(math.dist(a,b) for a,b in zip(xy,xy[1:]))
            guard_count = sum(m.data for m in received['collision_blocked'])
            modes = {m.data for m in received['navigation_mode']}
            assert minimum > 0
            assert all(len(s.ranges)==SCAN_COUNT and s.header.frame_id=='base_link'
                       for s in received['scan'])
            assert any(math.isfinite(r) for s in received['scan'] for r in s.ranges)
            assert any(t.header.frame_id=='odom' and t.child_frame_id=='base_link'
                       for m in received['tf'] for t in m.transforms)
            assert len(received['obstacles'][-1].markers)==len(WORLDS[world])+1
            assert len(received['waypoint_markers'][-1].markers)==1
            assert received['trajectory'][-1].header.frame_id=='odom'
            assert len(received['trajectory'][-1].poses)>5
            if avoidance:
                assert error <= 0.050001 and guard_count == 0 and 'avoid' in modes
                assert received['navigation_mode'][-1].data == 'reached'
                assert abs(received['cmd_vel'][-1].linear.x)<1e-8
                assert abs(received['cmd_vel'][-1].angular.z)<1e-8
            else:
                assert guard_count>0 and error>0.5 and 'reached' not in modes
            print(f'PASS {label}: final_error={error:.4f} m, '
                  f'min_clearance={minimum:.4f} m, path={length:.4f} m, '
                  f'guard_ticks={guard_count}, modes={sorted(modes)}', flush=True)
            out = os.environ.get('EVIDENCE_DIR')
            if out:
                with (Path(out)/(label+'.csv')).open('w') as stream:
                    writer = csv.writer(stream, lineterminator='\n')
                    writer.writerow(['elapsed_s','x_m','y_m','linear_m_s','angular_rad_s'])
                    start = odom[0].header.stamp
                    for m in odom:
                        stamp = m.header.stamp
                        p, v = m.pose.pose.position, m.twist.twist
                        elapsed = stamp.sec-start.sec+(stamp.nanosec-start.nanosec)/1e9
                        writer.writerow([elapsed,p.x,p.y,v.linear.x,v.angular.z])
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
        assert proc.returncode==0 and 'Traceback' not in output and '[ERROR]' not in output
        expected_algorithm = algorithm if avoidance else "direct"
        assert f"Algorithm: {expected_algorithm}" in output


if __name__ == '__main__':
    rclpy.init()
    try:
        check('single', 2.6)
        check('double', 3.7)
        check('single', 2.6, avoidance=False)
    finally:
        rclpy.try_shutdown()
