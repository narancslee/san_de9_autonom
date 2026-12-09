# Autonomous robot navigation

Sánta Roland · Széchenyi István University (2026/27/1)

Course: [Autonóm járművek és robotok programozása (GKNB_AUTM078)](https://sze-info.github.io/ajr/).

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)
[![ROS 2 validation](https://github.com/narancslee/san_de9_autonom/actions/workflows/ros2-validation.yml/badge.svg?branch=main)](https://github.com/narancslee/san_de9_autonom/actions/workflows/ros2-validation.yml)

**ENG:** A simulated differential-drive robot visits planar waypoints and
avoids static circular obstacles using LiDAR and odometry. The project
compares contour following with free-heading sector selection.

**HUN:** Autonóm robot szimulációja ROS 2 környezetben. A robot síkbeli
célpontokat keres fel és szimulált LiDAR, valamint odometria alapján kerüli
az akadályokat. A projekt a kontúrkövetést és a szektorválasztáson alapuló
navigációt hasonlítja össze.

![Sector navigation in RViz (2x playback)](img/navigation-preview.gif)

[Full RViz demonstration (71 s, MP4)](media/navigation-demo.mp4) —
four-waypoint route, contour and sector navigation on the same slalom
course, and controlled stop at an unreachable goal.

## Quick start: reproduce obstacle avoidance

On Linux with ROS 2 Humble, colcon and the declared ROS dependencies installed:

```bash
git clone https://github.com/narancslee/san_de9_autonom.git
cd san_de9_autonom
bash scripts/run_demo.sh
```

The script builds a fresh temporary workspace and verifies the sector
controller on the slalom course using the existing ROS integration observer.
No graphical session is needed. A successful run prints `PASS` and an
evidence directory containing the measured odometry CSV and launch log.
The repository's original measurements remain unchanged. The script uses
local-only DDS discovery and a separate domain by default; set
`ROS_DOMAIN_ID` to an unused domain if needed.

Verified on 2026-12-09 in an isolated ROS 2 Humble base container:
4.7326 m travelled, 0.0480 m final error, 0.1472 m minimum clearance,
zero guard interventions and clean node shutdown.

For dependency installation and interactive RViz demonstrations, use the
instructions below.

## Build and run

Requires ROS 2 Humble, colcon and rosdep (initialized and updated).

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/narancslee/san_de9_autonom.git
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

### Launch arguments

| Argument | Type | Default | Meaning |
| --- | --- | --- | --- |
| `goal_x` | float | `5.0` | Target x in metres |
| `goal_y` | float | `0.0` | Target y in metres |
| `waypoints` | string | empty | Ordered `x,y;x,y` route in metres; overrides the single target |
| `world` | string | `clear` | `clear`, `single`, `double`, `offset`, `slalom`, `gap`, `cluster`, `blocked_goal` |
| `avoidance` | bool | `true` | Enable reactive obstacle avoidance; false selects direct control |
| `algorithm` | string | `contour` | `contour` or `sector` |
| `mission_timeout` | float | `60.0` | Positive mission deadline in seconds, from the first accepted sensor pair |
| `sensor_timeout` | float | `0.5` | Positive freshness deadline in seconds after the last accepted pair |
| `rviz` | bool | `false` | Start the configured RViz display |
| `start_delay` | float | `0.0` | Controller start delay in seconds (nonnegative) |

List the launch arguments with
`ros2 launch san_de9_autonom autonomous_demo.launch.py --show-args`.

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

[ROS 2 topics, QoS, coordinate frames and inspection commands](docs/ros-communication.md).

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

### Automated headless validation

The [GitHub Actions workflow](.github/workflows/ros2-validation.yml)
runs on pushes and pull requests to main. It uses a ROS 2 Humble base
container to run the 12 unit tests, regenerate the 16 deterministic
comparison cases and check both CSVs byte-for-byte, then build and
verify the sector slalom demo. Logs, measured data, the source commit
and container image ID are uploaded as artifacts.
This is a headless smoke gate, not the full 16-case ROS campaign or
the graphical RViz validation; those retain their separate instructions
and recorded evidence.

## Scope

This is a planar software simulation with static circular obstacles, ideal
LiDAR and odometry, and two local navigation heuristics. It requires
neither Gazebo nor physical hardware. There is no SLAM, global route
planner or dynamic-obstacle prediction. The motion guard and watchdogs
are evaluated in simulation, not certified hardware safety functions.
A timeout does not establish that a goal is geometrically unreachable.

## Documentation

- [ROS 2 communication, QoS and TF](docs/ros-communication.md)
- [Algorithm comparison and experimental method](docs/algorithm-comparison.md)
- [Validation, measurement records and demonstrations](docs/validation.md)

## References

- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [ROS 2 Python publisher and subscriber tutorial](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)
- [SZE ROS 2 course](https://sze-info.github.io/ajr/)

GPT-6.2 (Sol) assisted with the implementation, testing, documentation and demonstration.

License: [GPL-3.0](LICENSE).
