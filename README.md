# san_de9_autonom

ROS 2 Humble Python package for simulating a differential-drive robot and
following waypoints in a two-dimensional plane. The robot uses odometry
and a simulated 360-degree laser scanner to navigate around static circular
obstacles using two selectable reactive algorithms. It does not use a physical robot or Gazebo.

## Build and run

With ROS 2 Humble, colcon and rosdep installed (rosdep initialized and updated):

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

The default world is clear and the default target is (5, 0). For the
obstacle demonstration, start a graphical ROS 2 environment with RViz installed:

```bash
ros2 launch san_de9_autonom autonomous_demo.launch.py world:=double goal_x:=3.7 rviz:=true
```

Omit `rviz:=true` for a headless run. Select the alternative sector-based
controller using:

```bash
ros2 launch san_de9_autonom autonomous_demo.launch.py world:=slalom goal_x:=4.3 algorithm:=sector rviz:=true
```

The default algorithm is `contour`. Available worlds: `clear`, `single`,
`double`, `offset`, `slalom`, `gap`, `cluster` and `blocked_goal`.
The last is an intentionally unreachable goal experiment.
Use `avoidance:=false` on the single-obstacle world to compare the original
controller with the range-based controller. The simulator still prevents
contact and the original controller does not reach the blocked goal.

To follow a route in the clear world:

```bash
ros2 launch san_de9_autonom autonomous_demo.launch.py 'waypoints:=1,0;1,1;0,1;0,0'
```

A single target can also be specified using `goal_x` and `goal_y`:

```bash
ros2 launch san_de9_autonom autonomous_demo.launch.py goal_x:=-2.0 goal_y:=1.0
```

The position and orientation can be monitored in another sourced terminal:

```bash
ros2 topic echo /odom
```

## How it works

The package contains two main nodes:

- `robot_simulator`: updates the position every 0.1 s and publishes odometry.
  It publishes an ideal laser scan, TF and the measured trajectory. It
  stops the simulated robot if no velocity command arrives for 1 s.
- `waypoint_controller`: calculates the velocity command from the difference
  between the target and the current position. It uses paired odometry and
  laser scan measurements for reactive obstacle avoidance.

```mermaid
graph LR
    WC["waypoint_controller"] -->|"/cmd_vel · geometry_msgs/Twist"| RS["robot_simulator"]
    RS -->|"/odom · nav_msgs/Odometry"| WC
    RS -->|"/scan · sensor_msgs/LaserScan"| WC
    RS -->|"/tf, /trajectory, /obstacles"| RV["RViz (optional)"]
    WC -->|"/waypoint_markers"| RV
```

The controller calculates the Euclidean distance and the heading error
to the active waypoint. For a heading error greater than 45 degrees the
robot turns on the spot; otherwise it moves forward with a speed
proportional to the distance and reduced according to the heading error.
Within the 5 cm tolerance it switches to the next waypoint. After the last
waypoint both commanded velocities are zero.

The simulator integrates the differential-drive (unicycle) kinematic model:

- dx/dt = v cos(yaw)
- dy/dt = v sin(yaw)
- d(yaw)/dt = angular velocity

| Parameter | Value |
| --- | --- |
| Distance gain | 0.8 |
| Heading gain | 2.0 |
| Maximum linear speed | 1 m/s |
| Maximum angular speed | 1.5 rad/s |
| Waypoint tolerance | 0.05 m |
| Simulation step | 0.1 s |

## Obstacle avoidance

The scanner casts 180 rays over a full circle, with a maximum range of 6 m.
The robot has a circular footprint with a radius of 0.18 m. The controller
does not receive the obstacle coordinates. It checks the laser returns in
a corridor along the goal direction, up to 1.1 m ahead.

If this corridor is blocked, the controller switches from goal following
to contour following, keeping the obstacle on its right. The closest laser
return defines a tangent direction, corrected according to a desired
surface distance of 0.43 m. Once the goal corridor is clear and the robot
is at least 0.10 m closer to the goal than at the entry point, it resumes
goal following.

This is a simple reactive contour-following heuristic, not a complete
Bug2 implementation or a global path planner. An alternative sector
controller evaluates 72 candidate headings against laser returns and
chooses a free direction balancing goal alignment, turning and previous
heading. Both are local heuristics. It is designed for the
provided static circular-obstacle worlds; it may fail in more complex
environments. The simulator has a separate conservative motion guard
that prevents the robot from advancing into an obstacle. A guard
intervention is published on `/collision_blocked`; it is not counted as
successful obstacle avoidance.

RViz displays the simulated robot, obstacles, waypoints, laser returns
and observed trajectory using the `odom` fixed frame. The graphical
client is optional. The controller publishes `/navigation_mode`
(`goal`, `avoid` or `reached`).

## Algorithm comparison

The two strategies can be compared on the same eight worlds with a
fixed-step Python experiment (seven reachable and one deliberately
unreachable target):

```bash
python3 -m experiments.compare --output data/comparison
```

Both controllers reached the seven reachable goals. The sector controller
travelled a shorter path in five of those worlds, tied on two, and
generally maintained less clearance. Both timed out on the blocked goal.

The headless ROS comparison independently confirmed the single-obstacle
and slalom results for both algorithms. On the slalom, the sector
controller travelled 4.73 m instead of 5.94 m (about 20% shorter),
with a smaller minimum clearance (0.147 m instead of 0.175 m).

![Measured ROS 2 trajectories](img/algorithm-comparison.svg)

See [comparison method, results and limitations](docs/algorithm-comparison.md).
The fixed-step experiment is separate from the ROS integration tests.
The contour controller remains the default.

## Testing

From the repository directory, run the pure Python tests:

```bash
python3 -m unittest discover -s test -v
```

After building and sourcing the ROS 2 workspace, the integration check
launches the nodes and verifies the actual odometry and velocity messages:

```bash
python3 test/check_ros_demo.py
python3 test/check_obstacle_demo.py
python3 test/check_algorithm_comparison.py
```

In a ROS 2 Humble container, the integration check produced the following
results on 2026-12-07. The final position error is measured from odometry.

| Scenario | Waypoints reached | Final error |
| --- | --- | --- |
| Target (5, 0) | 1/1 | 0.0464 m |
| Target (-1, 0) | 1/1 | 0.0492 m |
| Square route returning to origin | 4/4 | 0.0461 m |

All three earlier runs ended with zero linear and angular velocity and clean node
shutdown. They used an obstacle-free plane.

On 2026-12-08 the headless ROS 2 Humble obstacle checks produced these
results. Clearance is the sampled distance between the circular robot
footprint and the obstacle surface. Path length is calculated from received
odometry; guard ticks are observed interventions.

| Scenario | Reached | Final error | Minimum clearance | Travelled path | Guard ticks |
| --- | --- | --- | --- | --- | --- |
| Single obstacle, avoidance on | Yes | 0.0492 m | 0.3061 m | 3.1142 m | 0 |
| Double obstacle, avoidance on | Yes | 0.0483 m | 0.2307 m | 4.5331 m | 0 |
| Single obstacle, avoidance off | No | 1.9000 m | 0.0200 m | 0.7000 m | 11 |

The first obstacle-avoidance campaign passed all six headless integration
scenarios, including the expected blocked baseline, and seven Python tests.
After the second algorithm was added, all six regression scenarios and
four new comparison scenarios passed; all 12 Python tests passed. Scan, transform,
trajectory and marker messages were received during the obstacle checks.
The RViz configuration is provided but the graphical client itself was
not exercised during these headless campaigns.

Recorded trajectories: [single](data/obstacles/single.csv),
[double](data/obstacles/double.csv) and [baseline](data/obstacles/baseline.csv).
To record new obstacle trials, set `EVIDENCE_DIR` to an existing directory
when running `test/check_obstacle_demo.py`.

## Earlier 1D prototype

The following data and screenshot belong to the initial one-dimensional
version, not the current planar model.

![Initial 1D position measurements](img/position.svg)

Recorded data: [5 m run](data/goal_5m.csv) and
[-2 m run](data/goal_minus_2m.csv).

![Initial 1D ROS 2 demo](img/works01.png)

## References

- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [ROS 2 Python publisher and subscriber tutorial](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)
- [SZE ROS 2 course](https://sze-info.github.io/ajr/)

License: [GPL-3.0](LICENSE).
