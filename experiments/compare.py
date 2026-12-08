"""Reproducible, fixed-step comparison using the real controller classes.

No ROS transport in this experiment. Run from repository root with
python3 -m experiments.compare --output data/comparison
"""
import argparse
import csv
import math
from pathlib import Path

from san_de9_autonom.avoidance import AvoidingFollower
from san_de9_autonom.navigation import integrate_pose
from san_de9_autonom.sector_navigation import SectorFollower
from san_de9_autonom.world import (
    SCAN_COUNT, SCAN_MIN, SCAN_STEP, WORLDS, clearance, motion_blocked,
    scan_ranges,
)

DT = 0.1
MAX_STEPS = 600
CASES = (
    ('clear', (3.0, 0.0)),
    ('single', (2.6, 0.0)),
    ('double', (3.7, 0.0)),
    ('offset', (3.0, 0.0)),
    ('slalom', (4.3, 0.0)),
    ('gap', (3.2, 0.0)),
    ('cluster', (3.8, 0.0)),
    ('blocked_goal', (2.6, 0.0)),
)
ALGORITHMS = {'contour': AvoidingFollower, 'sector': SectorFollower}


def simulate(world, goal, algorithm, max_steps=MAX_STEPS):
    """Return metrics and a downsampled trajectory including the final pose."""
    obstacles = WORLDS[world]
    pose = (0.0, 0.0, 0.0)
    follower = ALGORITHMS[algorithm]([goal])
    minimum = clearance(*pose[:2], obstacles)
    travelled = 0.0
    guards = 0
    status = 'timeout'
    trajectory = [(0.0, *pose)]
    elapsed = 0.0
    for tick in range(1, max_steps+1):
        scan = zip((SCAN_MIN+i*SCAN_STEP for i in range(SCAN_COUNT)),
                   scan_ranges(*pose, obstacles))
        v, w = follower.update_scan(*pose, scan)
        assert math.isfinite(v) and math.isfinite(w)
        assert abs(v) <= follower.MAX_LINEAR and abs(w) <= follower.MAX_ANGULAR
        blocked = motion_blocked(*pose[:2], v, DT, obstacles)
        guards += int(blocked)
        new_pose = integrate_pose(*pose, 0.0 if blocked else v, w, DT)
        travelled += math.dist(pose[:2], new_pose[:2])
        pose = new_pose
        elapsed = tick*DT
        minimum = min(minimum, clearance(*pose[:2], obstacles))
        if tick % 5 == 0:
            trajectory.append((elapsed, *pose))
        if minimum <= 0.0:
            status = 'collision'
            break
        if follower.index == 1:
            status = 'reached'
            break
    if trajectory[-1][0] != elapsed:
        trajectory.append((elapsed, *pose))
    result = {
        'world': world, 'algorithm': algorithm, 'status': status,
        'time_s': f'{elapsed:.1f}', 'path_m': f'{travelled:.4f}',
        'min_clearance_m': f'{minimum:.4f}' if math.isfinite(minimum) else '',
        'final_error_m': f'{math.dist(pose[:2], goal):.4f}',
        'guard_ticks': guards,
    }
    return result, trajectory


def write_csv(path, rows):
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def run(output):
    output.mkdir(parents=True, exist_ok=True)
    results, traces = [], []
    for world, goal in CASES:
        for algorithm in ALGORITHMS:
            result, trajectory = simulate(world, goal, algorithm)
            results.append(result)
            for t, x, y, yaw in trajectory:
                traces.append({'world': world, 'algorithm': algorithm,
                               'time_s': f'{t:.1f}', 'x_m': f'{x:.5f}',
                               'y_m': f'{y:.5f}', 'yaw_rad': f'{yaw:.5f}'})
            print(result, flush=True)
    write_csv(output/'summary.csv', results)
    write_csv(output/'trajectories.csv', traces)
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('data/comparison'))
    run(parser.parse_args().output)
