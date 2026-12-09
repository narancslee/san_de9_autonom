# Validation history

These records distinguish the original one-dimensional prototype, headless
ROS 2 simulations and the graphical RViz check. All are simulated, not
physical robot experiments.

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
These were headless campaigns; the separate graphical check is documented below.

Recorded trajectories: [single](../data/obstacles/single.csv),
[double](../data/obstacles/double.csv) and [baseline](../data/obstacles/baseline.csv).
To record new obstacle trials, set `EVIDENCE_DIR` to an existing directory
when running `test/check_obstacle_demo.py`.

## Earlier 1D prototype

The following data and screenshot belong to the initial one-dimensional
version, not the current planar model.

![Initial 1D position measurements](../img/position.svg)

Recorded data: [5 m run](../data/goal_5m.csv) and
[-2 m run](../data/goal_minus_2m.csv).

![Initial 1D ROS 2 demo](../img/works01.png)

## Final quality check — 2026-12-08

The final candidate was built in three isolated ROS 2 Humble containers.
The 12 Python unit tests, six existing navigation regression checks, four
algorithm-comparison checks and six fault-handling checks passed. The
new fault tests use actual ROS message transport: four use injected
odometry and laser messages, while the two blocked-goal cases run the
simulator and controller together with a five-second mission timeout.

| Injected condition | Outcome | Observed time from fault injection |
| --- | --- | ---: |
| Missing scans | sensor_lost | 0.543 s |
| Missing odometry | sensor_lost | 0.527 s |
| Replayed identical timestamp | sensor_lost | 0.516 s |
| NaN laser return | sensor_invalid | 0.107 s |
| Blocked goal, contour | timed_out | 5 s configured deadline |
| Blocked goal, sector | timed_out | 5 s configured deadline |

After all sensor faults, fresh valid messages did not resume motion.
Both blocked-goal cases remained stationary after timeout. These are
observed simulation response times, not real-time safety guarantees.
The watchdog uses a monotonic timer; a fresh synchronized message pair
is required every 0.5 s by default. The mission deadline is 60 s by
default, measured from the first accepted pair.

An initial regression run revealed that the odometry observer had missed
the start of two runs due to discovery timing. The observer now allows
3 s of startup discovery and rejects incomplete position traces (origin
missing or adjacent timestamp gaps exceeding 0.25 s). All four final
comparison trials reproduced the earlier reported path lengths and
clearances. The original captured CSV files remain unchanged.

A separate ROS 2 Humble desktop container with Xvfb rendered RViz on the
slalom world using the sector algorithm. The controller reached the goal,
the visible robot and trajectory were checked, RViz reported Global Status
OK, and the simulator, controller and RViz exited cleanly on SIGINT.
The screenshot was captured from the running graphical application, not
constructed from a plot.

![RViz slalom after reaching the goal](../img/rviz-slalom.jpg)

The first graphical harness did not propagate SIGINT correctly to its
background launch process. The disposable container was stopped; a
foreground Python subprocess harness then passed the full graphical check,
including clean shutdown.

## Fresh-clone verification and demonstration — 2026-12-09

Source revision: `a009b5c0a12f2956be940ffe2de16939cc7b4438`
on `autonomous-navigation`. The source was cloned into a new workspace
and built using ROS 2 Humble in isolated containers. The 12 unit tests,
six navigation regression checks, four comparison checks and six
fault-handling checks passed. The environment had the required ROS
dependencies installed; installation on a blank operating system was not
part of this campaign.

The final comparison reproduced the previous single-obstacle and slalom
path lengths to four decimal places. Sensor-fault stop observations were
0.529 s (missing scans), 0.520 s (missing odometry), 0.526 s (replayed
timestamp), and 0.110 s (NaN return). Both blocked-goal controllers
stopped at the configured mission deadline.

Four RViz recordings were captured from a separate Humble desktop
container using a virtual X display. All four ended with zero linear and
angular velocity and clean simulator, controller and RViz shutdown.

| Recorded scenario | Observed outcome | Final position error |
| --- | --- | ---: |
| Four waypoints | 4/4 reached | 0.0461 m |
| Slalom, contour | Reached | 0.0474 m |
| Slalom, sector | Reached | 0.0480 m |
| Blocked goal | Timed out | 0.8709 m |

The [full demonstration](../media/navigation-demo.mp4) combines the real
screen recordings with scene labels, trimming only initial waiting time.
The [short preview](../img/navigation-preview.gif) is the recorded sector
trial, cropped to the RViz canvas and played at twice the original speed.
No trajectory was synthesized for the video or preview.
