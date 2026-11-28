# MSQTO simulation: Betaflight SITL + Gazebo

The custom MSQTO micro-drone (200 g, 10 cm, six ToF sensors) simulated in Gazebo 10
(Jetty), stabilised by real Betaflight firmware running as a Linux program (SITL), and
flown by a Python "offboard computer" that does position control, waypoints and path
planning.

```
fly.py (Python, 50 Hz) --RC sticks UDP 9004--> Betaflight SITL --motors UDP 9002--> bridge --> Gazebo physics
       ^                                                                     |
       +------------- ground truth UDP 9005 / ToF topics <-------------------+
```

**Start here:**
1. [docs/1_how_it_works.md](docs/1_how_it_works.md): drones, control loops, Gazebo,
   Betaflight and how they connect, from zero.
2. [docs/2_running_and_testing.md](docs/2_running_and_testing.md): setup, every
   command, troubleshooting, exercises.
3. [docs/3_navigation_roadmap.md](docs/3_navigation_roadmap.md): waypoints, ToF
   sensors, obstacle course, A* planning, and the path to GPS-denied flight.
4. [docs/4_tof_position_estimation.md](docs/4_tof_position_estimation.md): how the
   drone finds its position from the six ToF sensors + IMU alone (`--estimator tof`),
   step by step with worked numbers.
5. [docs/5_tof_localization_literature.md](docs/5_tof_localization_literature.md):
   the published ToF localization methods for micro-drones (MCL, NanoSLAM, plane-based
   graph SLAM, tinySLAM), compared, and what they mean for msqto.
6. [docs/6_nanoslam.md](docs/6_nanoslam.md): NanoSLAM ported to msqto
   (`msqto_sim/nanoslam`), the loop-closure test flight (`tools/slam_sim.py`) and
   its results.
7. [docs/7_slam_comparison.md](docs/7_slam_comparison.md): graph SLAM for sparse
   sensing (`msqto_sim/sparse_gslam`) and its head-to-head comparison with NanoSLAM.
8. [docs/8_graph_slam_explained.md](docs/8_graph_slam_explained.md): how graph SLAM
   works, step by step with worked numbers, our implementation, and flying it in
   Gazebo (`fly.py --estimator graphslam`).
9. [docs/9_curved_world.md](docs/9_curved_world.md): graph SLAM with cylinders, cones
   and a curved wall (`worlds/curved.sdf`), x/y/z-vs-time plots, why the ToF
   odometry fails there, and why the median (not the mean) per zone column.
10. [docs/10_localization_explained.md](docs/10_localization_explained.md): **start here
   for localization**. The whole pipeline end to end (ToF odometry → graph SLAM →
   correction), and for every part what came from the graph SLAM / NanoSLAM GitHub
   repositories and what we wrote ourselves.

## Quick start (Ubuntu machine, after the one-time setup in guide 2)

```bash
cd ~/msqto/simulation
bash scripts/start_betaflight.sh                 # terminal 1
bash scripts/start_gazebo.sh                     # terminal 2 (or: ... obstacle_course)
/usr/bin/python3 fly.py check                    # terminal 3, then: hover | rise |
                                                 #   waypoints missions/square.json | navigate
python3 tools/plot_flight.py logs/flight_check_<time>.csv
```

## Layout

| Path | Contents |
|---|---|
| `fly.py` | mission runner (entry point) |
| `msqto_sim/` | `bf_link` (UDP/MSP links), `control` (position/velocity/attitude cascade), `guidance` (smooth waypoint following), `flight` (missions, safety, logs), `estimate` (noisy position), `tof_estimate` (position from ToF + IMU only), `tof`, `tof_model` (ray-traced ToF), `planner` |
| `models/` | `params.json` + `build_model.py` → generated `msqto/model.sdf` (drone + ToF sensors) |
| `worlds/` | `lab.sdf` (empty floor), `obstacle_course.sdf` (slalom, pillars, tunnel), `corridor.sdf` (1 m × 6 m, for ToF-only flight) |
| `missions/` | waypoint files (`square.json`, planned `obstacle_course.json`, `helix.csv`) |
| `bridge/` | `MsqtoBetaflightBridge` Gazebo plugin (C++) |
| `betaflight/` | reference `eeprom.bin` config, required `scheduler_fix.patch` |
| `scripts/` | `start_betaflight.sh`, `start_gazebo.sh` |
| `tools/` | `bf_cli.py`, `ground_test.py`, `plan_path.py`, `plot_flight.py`, `stand_in_sim.py`, `dry_run.py`, `waypoint_error.py`, `plot_mission.py`, `animate_flight.py`, `tof_compare.py`, `plot_estimate.py` |
| `tests/` | offline checks: `python3 -m unittest discover -s tests` |
| `archive/` | earlier stages (X3 baseline, velocity-control v1, Betaflight bring-up) |

## Status

* **Validated in Gazebo (1 Nov 2026, reorganised code):** `fly.py check`, `hover`,
  `rise`, `waypoints missions/square.json`, the six ToF sensors, the obstacle-course
  world, the planned course mission and `navigate` (A* + ToF stop), all with Betaflight
  in the loop.
* **Roadmap M2** (imperfect position): `fly.py ... --noisy` flies on ground truth
  with added noise, drift and delay; `tools/plot_flight.py LOG --world WORLD` reports the
  estimate error and the closest approach to obstacles. See guide 3.
* **Roadmap M3 (validated in Gazebo, 11 Nov 2026):** position from the ToF sensors + IMU
  only, no ground truth: `fly.py ... --estimator tof` in `worlds/corridor.sdf` flew the
  corridor mission with 0.6 / 0.1 / 0.4 cm RMS error (x / y / height).
  `tools/plot_estimate.py LOG` compares the estimate with the truth. See guide 4.
* Ideal simulation: perfect sensors, ground-truth position, provisional
  mass/inertia/thrust. It validates software, not the aircraft.
