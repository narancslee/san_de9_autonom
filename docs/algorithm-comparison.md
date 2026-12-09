# Reactive navigation comparison

The project compares two local controllers using identical odometry,
range-sensor data, waypoint targets and differential-drive kinematics.
Neither controller receives the true obstacle coordinates. The geometry
is used only by the simulator, independent motion guard and evaluator.

## Controller 1: contour following

When a 0.32 m half-width corridor towards the goal is blocked, trace the
obstacle with a right-hand rule and a desired 0.43 m sensor-to-surface
distance. Resume goal tracking if the corridor clears and the distance
to the goal has improved by 0.10 m.

## Controller 2: free-heading sector selection

The sector controller uses instantaneous laser returns instead of maintaining
a contour-following state around an obstacle. Its lookahead is 1.05 m.
For each of 72 bearings spaced 5 degrees apart, it rejects candidates
whose finite line segment is within 0.32 m of a range return.

The remaining candidates are ranked by the sum of angular deviation from
the goal, 0.25 times angular deviation from the robot heading, and 0.35
times angular deviation from the previous world-frame chosen heading.
When the direct goal segment is free, that heading takes priority.
Large heading changes require rotation before forward motion; the actual
short forward corridor must also be clear. Avoidance speed is capped at
0.55 m/s. If every sector is blocked, both commanded velocities are zero.

The method is inspired by the sector-selection idea of VFH, but is not
a reproduction of the original occupancy-grid/polar-histogram algorithm.
It has no map, global search or completeness guarantee.

Reference: J. Borenstein and Y. Koren, “The Vector Field Histogram—Fast
Obstacle Avoidance for Mobile Robots,” IEEE Transactions on Robotics and
Automation, vol. 7, no. 3, pp. 278–288, 1991.
[Publication](https://dblp.org/rec/journals/trob/BorensteinK91.html).

## Deterministic experiment (no ROS transport)

Run from the repository root:

```bash
python3 -m experiments.compare --output /tmp/san_de9_comparison
```

The same eight worlds, initial pose (0, 0, 0), ideal 180-ray scan,
0.1-second fixed integration step, guard and 60 simulated-second deadline
are used for both controllers. Each scenario is a single deterministic
development trial, not a held-out test or a statistical population.
The goal tolerance is 0.05 m. A timeout is a failed navigation attempt,
not a collision or a reached goal. Clearance is sampled from the circular
robot footprint to the closest obstacle surface. The empty clearance
field in the clear world means no obstacle exists. Path length is the sum
of step-to-step centre displacements. The trajectory CSV is downsampled
to 0.5 s with the last point included; metrics use every step.

| World | Goal (x,y) | Contour time | Sector time | Contour path | Sector path |
| --- | --- | ---: | ---: | ---: | ---: |
| Clear | (3,0) | 5.8 s | 5.8 s | 2.954 m | 2.954 m |
| Single | (2.6,0) | 7.8 s | 7.6 s | 3.114 m | 2.961 m |
| Double | (3.7,0) | 11.7 s | 9.9 s | 4.533 m | 4.187 m |
| Offset | (3,0) | 7.9 s | 7.3 s | 3.302 m | 3.181 m |
| Slalom | (4.3,0) | 14.9 s | 10.2 s | 5.937 m | 4.733 m |
| Gap | (3.2,0) | 6.0 s | 6.0 s | 3.154 m | 3.154 m |
| Cluster | (3.8,0) | 11.0 s | 9.6 s | 4.685 m | 4.534 m |
| Blocked goal | (2.6,0) | timeout | timeout | 26.810 m | 33.178 m |

Both reached all seven reachable targets; the deliberately unreachable
goal is inside a circle and both timed out. Neither required guard
intervention in these fixed-step trials. The sector controller takes a
shorter path in five worlds, ties in two, but leaves less clearance in
the five worlds. For example, on the slalom the paths are 5.937 m and
4.733 m, while minimum clearances are 0.1753 m and 0.1472 m.

[Summary CSV](../data/comparison/summary.csv) and
[trajectory CSV](../data/comparison/trajectories.csv).

## Headless ROS 2 Humble comparison

The same controllers were also launched in ROS 2 Humble containers on
2026-12-08. The observer received odometry, commands, laser scans, TF,
navigation mode, trajectory and markers, verified zero final commands
and clean node shutdown, and independently calculated these metrics
from received odometry. Guard ticks count observed interventions.

| World | Algorithm | Final error | Minimum clearance | Travelled path | Guard ticks |
| --- | --- | ---: | ---: | ---: | ---: |
| Single | Contour | 0.0492 m | 0.3061 m | 3.1142 m | 0 |
| Single | Sector | 0.0478 m | 0.1459 m | 2.9611 m | 0 |
| Slalom | Contour | 0.0474 m | 0.1753 m | 5.9369 m | 0 |
| Slalom | Sector | 0.0480 m | 0.1472 m | 4.7326 m | 0 |

All four trials reached their targets. The six previously implemented
integration checks also passed in a separate container, and all 12
Python tests passed in both. The ROS tests are narrower than the eight-world
offline comparison; they do not prove all eight scenarios via ROS.

![Measured ROS 2 trajectories](../img/algorithm-comparison.svg)

Raw observed odometry:
[single contour](../data/comparison/ros/single_contour.csv),
[single sector](../data/comparison/ros/single_sector.csv),
[slalom contour](../data/comparison/ros/slalom_contour.csv),
[slalom sector](../data/comparison/ros/slalom_sector.csv).

After building and sourcing the ROS workspace, reproduce the four
headless checks and plot from the repository root:

```bash
run_dir=$(mktemp -d)
EVIDENCE_DIR="$run_dir" python3 test/check_algorithm_comparison.py
python3 -m experiments.plot_comparison --source "$run_dir" --output "$run_dir/comparison.svg"
echo "$run_dir"
```

These commands keep the committed measurement data unchanged. The graphic
uses actual recorded simulated odometry, not a planned path
or an RViz screenshot. A separate [graphical RViz verification](validation.md) has also passed.

## Limits

These are ideal simulation results, not physical robot safety tests.
There is no sensor noise, latency modelling, dynamic obstacle prediction,
or proof of reaching every geometrically accessible target. The blocked
goal demonstrates a local-planner limitation; the experiment stops at
its deadline. The ROS controller now also latches a stopped state after
its configured mission timeout (default 60 s); this is not a proof that
the target is unreachable. The sector algorithm is optional and the existing contour
strategy remains the default.
