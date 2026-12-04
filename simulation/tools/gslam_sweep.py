#!/usr/bin/env python3
"""Tune the ORIGINAL sparse-gslam's parameters (sparse_gslam_ros/config/slam.yaml) on
several recorded flights at once, offline (Linux, Docker image built):

  python3 tools/gslam_sweep.py                       # the flights and variants below
  python3 tools/gslam_sweep.py --only base score0.6  # some variants only

Each variant = the base config with a few values changed. For every variant and flight it
runs sparse_gslam_ros/run_offline.sh (the original's log_runner, unchanged) and reads the
error against Gazebo's truth. Prints one table (RMSE / max in cm, accepted loop closures)
and writes it to logs/gslam/sweep.txt. Only parameters change, never the original's code.
"""
import argparse
import os
import subprocess
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM / 'tools'))
import gslam_original  # noqa: E402

# Gazebo flights: (log, world). Two with 0.1 deg/s gyro drift, one without.
FLIGHTS = [
    ('logs/flight_waypoints_20261201_111559.csv', 'worlds/rooms.sdf'),   # rooms, drift
    ('logs/flight_waypoints_20261130_221109.csv', 'worlds/loop.sdf'),    # loop, drift
    ('logs/flight_waypoints_20261201_110830.csv', 'worlds/rooms.sdf'),   # rooms, no drift
]

VARIANTS = {
    'base': {},
    'score0.6': {'loop_closure_min_score': 0.6},
    'score0.55': {'loop_closure_min_score': 0.55},
    'traj5': {'last_traj_length': 5.0},
    'submap6': {'submap_trajectory_length': 6.0},
    'orig_lengths': {'last_traj_length': 5.0, 'submap_trajectory_length': 6.0},
    'not_match2': {'last_submap_not_match': 2},
    'every7': {'match_interval': 7},
    'wide': {'linear_search_window': 2.0, 'angular_search_window': 0.5},
    'score0.6_traj5_every7': {'loop_closure_min_score': 0.6, 'last_traj_length': 5.0, 'match_interval': 7},
}


def write_config(name, changes):
    base = (SIM / 'sparse_gslam_ros/config/slam.yaml').read_text().splitlines()
    out = []
    for line in base:
        key = line.split(':', 1)[0].strip()
        if key in changes and not line.lstrip().startswith('#'):
            line = f'{key}: {changes[key]}    # sweep: {name}'
        out.append(line)
    rel = Path('logs/gslam/sweep') / f'{name}.yaml'
    (SIM / rel).parent.mkdir(parents=True, exist_ok=True)
    (SIM / rel).write_text('\n'.join(out) + '\n')
    return rel


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', nargs='*', help='variant names (default: all)')
    args = ap.parse_args()
    names = args.only or list(VARIANTS)
    flights = [(log, world) for log, world in FLIGHTS if (SIM / log).exists()]
    if not flights:
        sys.exit('none of the sweep flights are in logs/')
    head = f'{"variant":24s}' + ''.join(f' {Path(log).stem[-15:]:>24s}' for log, _ in flights) + f' {"mean RMSE":>10s}'
    lines = [head, f'{"":24s}' + ''.join(f' {"RMSE / max cm, loops":>24s}' for _ in flights)]
    print(lines[0], flush=True)
    for name in names:
        cfg = write_config(name, VARIANTS[name])
        cells, rmses = [], []
        for log, world in flights:
            env = dict(os.environ, SLAM_CONFIG=str(cfg), SKIP_PREPARE='1', NO_SCORE='1')
            r = subprocess.run(['bash', 'sparse_gslam_ros/run_offline.sh', log, '--world', world],
                               cwd=SIM, env=env, capture_output=True, text=True)
            if r.returncode != 0:
                cells.append(f'{"failed":>24s}')
                print(r.stdout[-1500:], r.stderr[-1500:], file=sys.stderr)
                continue
            rmse, worst, loops = gslam_original.original_error(SIM / log)
            rmses.append(rmse)
            cells.append(f' {rmse:7.1f} / {worst:6.1f}, {loops:3d}'.rjust(24))
        mean = sum(rmses) / len(rmses) if rmses else float('nan')
        line = f'{name:24s}' + ''.join(f' {c}' for c in cells) + f' {mean:10.1f}'
        lines.append(line)
        print(line, flush=True)
    (SIM / 'logs/gslam/sweep.txt').write_text('\n'.join(lines) + '\n')
    print('\nTable: logs/gslam/sweep.txt. Variants are in tools/gslam_sweep.py; their configs in logs/gslam/sweep/.')


if __name__ == '__main__':
    main()
