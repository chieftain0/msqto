# ROS 2 localization (imu_filter_madgwick + robot_localization), in Docker

This replaces our own odometry, step by step, with standard ROS 2 packages. They're installed from apt and **unchanged**; only their YAML parameters are ours.

| Step | What | Status |
|---|---|---|
| A | raw IMU → `imu_filter_madgwick` (orientation) → `robot_localization` EKF; replaces Gazebo's perfect attitude | this folder |
| B | an ICP package for x / y, fused in the same EKF | next |
| C | the EKF's odometry fed to the original graph SLAM (`sparse_gslam_ros/`) | after B |

**Frames** (REP-105):
- `base_link` is the drone.
- `odom` is the smooth frame the EKF integrates in. It never jumps, but it drifts.
- `map` is the corrected frame. Graph SLAM publishes `map → odom`.

**The IMU:** a standard Gazebo IMU sensor on the drone (`models/msqto/model.sdf`, topic `/msqto/imu`, 200 Hz) with typical MEMS noise and a random gyro bias of about 0.1°/s per run. Every world loads `gz-sim-imu-system`. On the real drone the raw IMU will have to come from the flight controller instead. Note that Betaflight's `MSP_RAW_IMU` reports gyro rates in whole °/s, too coarse for this, so that needs a different route.

There's **no magnetometer**, so yaw comes from integrating the gyro and drifts with its bias. That's expected; correcting it is SLAM's job (`map → odom`).

| File | |
|---|---|
| `Dockerfile` | `ros:jazzy-ros-base` + `ros-jazzy-robot-localization` + `ros-jazzy-imu-filter-madgwick` (apt) |
| `config/madgwick.yaml`, `config/ekf.yaml` | the packages' parameters |
| `localization.launch.py` | starts both, plus the bridge |
| `msqto_bridge.py` | ours: ZeroMQ ↔ ROS 2 topics. Raw IMU in on tcp 5610 → `imu/data_raw`; `imu/data` + `odometry/filtered` out on tcp 5611 |
| `build.sh`, `run.sh` | build the image; start the pipeline (at most 1 core, low priority) |

## Run (Linux)

**Once:** build this image (a few minutes). The Gazebo IMU system is part of gz-sim, so nothing else needs building:

```bash
cd ~/msqto/simulation && bash ros2_localization/build.sh
```

**Each flight** uses four terminals:
1. `bash scripts/start_betaflight.sh`
2. `bash scripts/start_gazebo.sh rooms`
3. Start the ROS 2 pipeline:
   ```bash
   bash ros2_localization/run.sh
   ```
4. Fly:
   ```bash
   /usr/bin/python3 fly.py waypoints missions/rooms.json --estimator tof --attitude ros2
   ```

Then check the attitude error:

```bash
python3 tools/plot_attitude.py logs/flight_waypoints_<time>.csv
```

`--attitude ros2` also works with `--estimator graphslam` and `graphslam-original`. With those, leave `--gyro-bias-dps` at 0: the IMU now has a real bias.
