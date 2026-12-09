# ROS 2 communication

The launch file starts two Python nodes and optionally RViz. The controller
uses only odometry and range measurements, not the simulator's obstacle map.
The simulator consumes velocity commands and publishes the resulting state.

## Application topics

Names below assume the default root namespace. Simulator (S) means
`robot_simulator`; controller (C) means `waypoint_controller`.

| Topic | ROS message type | Publisher | Subscriber / use | Publication |
| --- | --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | C | S: linear x, angular z | Accepted sensor pair; stopped/waiting watchdog |
| `/odom` | `nav_msgs/msg/Odometry` | S | C: pose and velocity | 10 Hz |
| `/scan` | `sensor_msgs/msg/LaserScan` | S | C: ranges; RViz | 10 Hz |
| `/tf` | `tf2_msgs/msg/TFMessage` | S | RViz TF listener | 10 Hz |
| `/trajectory` | `nav_msgs/msg/Path` | S | RViz: travelled path | 10 Hz |
| `/obstacles` | `visualization_msgs/msg/MarkerArray` | S | RViz: obstacles and robot | 10 Hz |
| `/collision_blocked` | `std_msgs/msg/Bool` | S | Diagnostics and integration tests | 10 Hz |
| `/waypoint_markers` | `visualization_msgs/msg/MarkerArray` | C | RViz: waypoint status | Accepted sensor pair until terminal state |
| `/navigation_mode` | `std_msgs/msg/String` | C | Diagnostics and integration tests | Accepted pair; stopped/waiting watchdog |

The simulator timer period is 0.1 s. The controller processes each new
matching pair once, so active control is nominally 10 Hz, not a hard
real-time guarantee. Its watchdog runs every 0.1 s on a steady clock and
publishes zero velocity in waiting and terminal states. A transition to
`reached` can publish the mode more than once in the same cycle.
The path is published each simulator tick, but points are appended only
after at least 0.015 m displacement; at most 2,000 points are retained.

## QoS and coordinate frames

The explicit application publishers and subscriptions use the integer
queue-depth argument 10: KEEP_LAST history, depth 10, with the default
RELIABLE and VOLATILE policies in rclpy. The TF broadcaster uses the
tf2_ros library's default dynamic-transform profile instead. RELIABLE
is appropriate for the small local simulation; a real high-rate sensor
may warrant a different profile, such as best-effort sensor-data QoS.
VOLATILE does not retain historical samples for late subscribers.

Odometry, path and waypoint markers use `odom`. The laser scan and robot
marker use `base_link`; the simulator broadcasts the dynamic
`odom -> base_link` transform. Obstacle markers are in `odom`.
The scan and odometry use the same simulation-update timestamp. The
controller discards mismatched or non-increasing pairs and checks their
content before issuing a command. Missing fresh pairs cause a watchdog stop.

There is no service or action interface: continuous streaming data and
commands are exchanged through topics; the route and controller choice
are launch parameters. The built-in ROS parameter services are separate.

## Inspect the running system

Start the demo, then in another terminal source the same workspace:

```bash
ros2 node list
ros2 node info /waypoint_controller
ros2 topic list -t
ros2 topic info /scan --verbose
ros2 topic info /cmd_vel --verbose
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

A headless inspection of source revision
`ee0970d6a71c4be645ea3af446a8947cf484eb50` in ROS 2 Humble confirmed all
nine publishers and the three inter-node subscriptions above. All
observed endpoints reported RELIABLE and VOLATILE. The middleware
introspection reported unknown history and depth, so the explicit queue
settings are taken from the source rather than claimed as measurements.
The observer received 31 odometry and 31 mode samples in approximately
3.01 s. RViz was not started for that inspection; its subscriptions are
described from the configuration and the earlier graphical checks.

References: [ROS 2 QoS concepts](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
and [tf2 concepts](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Tf2.html).
