#!/usr/bin/env python3
"""How good was graph SLAM? (flights with --estimator graphslam)

  python3 tools/plot_slam.py logs/flight_waypoints_<time>.csv [--world worlds/loop.sdf]

Prints the horizontal position error against Gazebo's truth (RMSE, max) of
  odometry     the ToF + IMU estimate SLAM starts from (guide 4), with any test
               errors added (--odom-scale, --gyro-bias-dps)
  SLAM         what the controller flew on (odometry corrected by graph SLAM)
and the map error (distance of each SLAM map point to the nearest real wall). Writes
<log>_slamplot.png (needs matplotlib): top view with walls, true / odometry / SLAM
paths, the SLAM map and loop closures, and the error over time.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))


def rmse(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else math.nan


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('--world', type=Path, default=SIM / 'worlds/loop.sdf',
                    help='world the flight was in, for the walls and the map error (default loop)')
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.log, newline='')))
    if not rows or 'odom_x' not in rows[0]:
        raise SystemExit('this log has no SLAM columns: fly with --estimator graphslam')
    rows = [r for r in rows if r['odom_x'] != 'nan' and r['phase'] not in ('takeoff', 'land')]
    t = [float(r['t_s']) for r in rows]
    true = [(float(r['true_x']), float(r['true_y'])) for r in rows]
    slam = [(float(r['x']), float(r['y'])) for r in rows]
    odom = [(float(r['odom_x']), float(r['odom_y'])) for r in rows]
    e_slam = [math.dist(a, b) for a, b in zip(slam, true)]
    e_odom = [math.dist(a, b) for a, b in zip(odom, true)]
    stem = str(args.log)[:-4]
    map_pts = []
    if Path(stem + '_slam_map.csv').exists():
        map_pts = [(float(r['x']), float(r['y'])) for r in csv.DictReader(open(stem + '_slam_map.csv'))]
    obstacles = []
    if args.world.exists():
        from msqto_sim import planner
        obstacles = [o for o in planner.load_obstacles(args.world) if not o.name.startswith('ground/')]
    print(f'{len(rows)} samples, {t[-1] - t[0]:.0f} s, {rows[-1]["slam_kf"]} keyframes, '
          f'{rows[-1]["slam_lines"]} wall lines, {rows[-1]["slam_loops"]} loop closures, '
          f'max SLAM lag {max(int(r["slam_lag"]) for r in rows)} frames')
    print(f'{"":22s} {"RMSE cm":>8s} {"max cm":>8s}')
    print(f'{"odometry (guide 4)":22s} {rmse(e_odom) * 100:8.1f} {max(e_odom) * 100:8.1f}')
    print(f'{"graph SLAM (flown on)":22s} {rmse(e_slam) * 100:8.1f} {max(e_slam) * 100:8.1f}')
    if map_pts and obstacles:
        d = [min(o.distance((x, y, 0.8)) for o in obstacles) for x, y in map_pts[::3]]
        print(f'{"map points to walls":22s} {rmse(d) * 100:8.1f}')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig, ax = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={'width_ratios': [1.3, 1]})
    a = ax[0]
    for o in obstacles:
        lo, hi = o.world_aabb()
        a.add_patch(Rectangle((lo[0], lo[1]), hi[0] - lo[0], hi[1] - lo[1], color='0.75'))
    if map_pts:
        a.plot(*zip(*map_pts[::2]), '.', ms=1, color='C0', alpha=0.4, label='SLAM map')
    a.plot(*zip(*true), 'k-', lw=1.2, label='truth (Gazebo)')
    a.plot(*zip(*odom), '-', color='C3', lw=1, label='odometry')
    a.plot(*zip(*slam), '--', color='C0', lw=1.2, label='graph SLAM (flown on)')
    a.plot([float(r['sp_x']) for r in rows], [float(r['sp_y']) for r in rows], ':', color='C2', lw=0.8,
           label='setpoint')
    a.set(xlabel='x (m)', ylabel='y (m)', title='Top view')
    a.set_aspect('equal', adjustable='datalim')
    a.grid(alpha=0.3)
    a.legend(fontsize=7, loc='upper right')
    a = ax[1]
    a.plot(t, [v * 100 for v in e_odom], color='C3', lw=1, label='odometry')
    a.plot(t, [v * 100 for v in e_slam], color='C0', lw=1, label='graph SLAM')
    loops = [int(r['slam_loops']) for r in rows]
    for i in range(1, len(rows)):
        if loops[i] > loops[i - 1]:
            a.axvline(t[i], color='C1', lw=0.8, alpha=0.6)
    a.set(xlabel='time (s)', ylabel='horizontal error (cm)', title='Error vs truth (orange: loop closures)')
    a.grid(alpha=0.3)
    a.legend(fontsize=8)
    fig.suptitle(f'{args.log.name}: graph SLAM on ToF + IMU odometry')
    fig.tight_layout()
    out = stem + '_slamplot.png'
    fig.savefig(out, dpi=110)
    print('Plot:', out)


if __name__ == '__main__':
    main()
