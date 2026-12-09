# san_de9_autonom

ROS 2 Humble simulation of a differential-drive robot following multiple
waypoints in a two-dimensional environment with static circular obstacles.
Two reactive navigation strategies use simulated LiDAR and odometry.
The project is a software simulation; it does not require Gazebo or a physical robot.

![Sector navigation in RViz (2x playback)](img/navigation-preview.gif)

[Full RViz demonstration (71 s, MP4)](media/navigation-demo.mp4) —
four-waypoint route, contour and sector navigation on the same slalom
course, and controlled stop at an unreachable goal.

## Build and run

Requires ROS 2 Humble, colcon and rosdep (initialized and updated).
The current review version is on the `autonomous-navigation` branch.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --branch autonomous-navigation https://github.com/narancslee/san_de9_autonom.git
cd ~/ros2_ws
rosdep install --from-paths src/san_de9_autonom --ignore-src -r -y
colcon build --packages-select san_de9_autonom --symlink-install
source install/setup.bash
ros2 launch san_de9_autonom autonomous_demo.launch.py
```

The default target is (5, 0) in an empty world. In a graphical ROS environment
with RViz installed, try the following demonstrations:

```bash
# Multiple waypoints
ros2 launch san_de9_autonom autonomous_demo.launch.py 'waypoints:=1,0;1,1;0,1;0,0' rviz:=true

# Same slalom course, two controllers
ros2 launch san_de9_autonom autonomous_demo.launch.py world:=slalom goal_x:=4.3 algorithm:=contour rviz:=true
ros2 launch san_de9_autonom autonomous_demo.launch.py world:=slalom goal_x:=4.3 algorithm:=sector rviz:=true

# Unreachable target with a five-second mission deadline
ros2 launch san_de9_autonom autonomous_demo.launch.py world:=blocked_goal goal_x:=2.6 mission_timeout:=5.0 rviz:=true
```

Stop each demonstration with Ctrl+C before starting another.
Omit `rviz:=true` for headless operation; add `start_delay:=3.0` to
view the initial scene before motion starts. Other launch parameters
include `goal_y` and `avoidance:=false` for the direct-controller baseline.

Available worlds: `clear`, `single`, `double`, `offset`, `slalom`,
`gap`, `cluster`, `blocked_goal`.

## Architecture

```mermaid
graph LR
    WC["waypoint_controller"] -->|"/cmd_vel · Twist"| RS["robot_simulator"]
    RS -->|"/odom · Odometry"| WC
    RS -->|"/scan · LaserScan"| WC
    RS -->|"/tf, /trajectory, /obstacles"| RV["RViz (optional)"]
    WC -->|"/waypoint_markers"| RV
```

The simulator integrates the unicycle model at 0.1 s intervals:

- dx/dt = v cos(yaw)
- dy/dt = v sin(yaw)
- d(yaw)/dt = angular velocity

The controller calculates distance and heading error from synchronized
odometry and laser scans. For heading errors above 45 degrees it turns
on the spot; otherwise it drives toward the active waypoint. It switches
to the next waypoint within the 5 cm tolerance.

| Parameter | Value |
| --- | --- |
| Distance / heading gain | 0.8 / 2.0 |
| Maximum linear / angular speed | 1 m/s / 1.5 rad/s |
| Waypoint tolerance | 0.05 m |
| Robot radius | 0.18 m |
| LiDAR | 180 rays, 360 degrees, 6 m range |

## Navigation and fault handling

- **Contour following (default):** checks a 1.1 m goal corridor, follows
  an obstacle on its right with a desired surface distance of 0.43 m,
  and returns to goal following when the corridor is clear and progress
  is at least 0.10 m.
- **Sector selection:** evaluates 72 candidate headings using laser
  returns, balancing goal alignment, turning and heading consistency.
  Both approaches are local heuristics, not complete global planners.
- **Safety in simulation:** an independent motion guard prevents contact;
  the simulator stops after 1 s without commands. The controller stops
  on missing or invalid sensor input (0.5 s default sensor timeout,
  5 s initial grace period) or a mission deadline (60 s by default).
  Terminal states remain stopped until restart.

Monitor the controller with `ros2 topic echo /navigation_mode`.
States: `waiting`, `goal`, `avoid`, `reached`, `timed_out`,
`sensor_lost`, `sensor_invalid`. A timeout is not proof of geometric
unreachability.

## Results

In the deterministic eight-world comparison, both controllers reached
all seven reachable goals and timed out on the blocked goal. The sector
controller produced shorter paths in five worlds, tied in two, and
generally maintained less clearance.

The ROS 2 slalom comparison independently reproduced the following:

| Metric | Contour | Sector |
| --- | ---: | ---: |
| Measured path | 5.9369 m | 4.7326 m |
| Final error | 0.0474 m | 0.0480 m |
| Minimum sampled clearance | 0.1753 m | 0.1472 m |
| Collision guard interventions | 0 | 0 |

Sector navigation reduced the measured slalom path length by about 20.3%,
at the expense of smaller clearance. The contour controller remains the default.

![Measured ROS 2 trajectories](img/algorithm-comparison.svg)

[Comparison methodology, full results and limitations](docs/algorithm-comparison.md) ·
[Validation history and recorded data](docs/validation.md)

## Reproduce the tests

From the repository directory, after building and sourcing the ROS workspace:

```bash
python3 -m unittest discover -s test -v
python3 -m experiments.compare --output /tmp/san_de9_comparison
python3 test/check_ros_demo.py
python3 test/check_obstacle_demo.py
python3 test/check_algorithm_comparison.py
python3 test/check_fault_handling.py
```

Final verification from a fresh clone: 12 unit tests, 16 headless ROS 2
checks and four graphical RViz demonstrations passed. The results are
simulation measurements, not certification for physical robot operation.

## References

- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [ROS 2 Python publisher and subscriber tutorial](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)
- [SZE ROS 2 course](https://sze-info.github.io/ajr/)

ChatGPT contributed implementation and revisions for planar kinematics,
navigation, simulated LiDAR, both obstacle-avoidance heuristics, visualization,
benchmarks, fault handling, tests, documentation and demo preparation.

License: [GPL-3.0](LICENSE).
