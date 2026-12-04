# The original graph SLAM, run unchanged in Docker

The graph SLAM we use is **"Efficient 2D Graph SLAM for Sparse Sensing"** (Zhou et al., IROS 2022, [shiftlab-nanodrone/sparse-gslam](https://github.com/shiftlab-nanodrone/sparse-gslam), MIT licence). Its C++ code needs:
- ROS 1 Noetic (Ubuntu 20.04)
- Google Cartographer, built from source
- g2o, built with two specific settings

None of these install on our Ubuntu 24.04 machine. This folder builds them, and the original package **unchanged**, in a Docker container.

The earlier Python re-implementation (`msqto_sim/sparse_gslam/`, guide 7) is kept for comparison only.

| File | What it does |
|---|---|
| `Dockerfile` | The original README's install steps, written down. Each upstream repository is pinned to a commit. |
| `build.sh` | Builds the image `msqto/sparse-gslam:c772618`. |
| `run.sh` | Opens a shell in the container. `simulation/` is mounted at `/sim`, and the container uses the host network. |

## 1. Install Docker (Linux, once)

```bash
sudo apt update && sudo apt install -y docker.io docker-buildx
```

Then let your user run Docker without `sudo`:

```bash
sudo usermod -aG docker $USER
```

**Log out and back in** for the group change to apply. Then check that Docker works:

```bash
docker run --rm hello-world
```

## 2. Build the image (once, 30–60 min)

```bash
cd ~/msqto/simulation && bash sparse_gslam_ros/build.sh
```

The build:
1. installs the ROS packages from the README,
2. builds Abseil and Cartographer (pinned to June 2022, when sparse-gslam was written),
3. builds g2o from `libg2o-release` (`release/noetic/libg2o`) with `G2O_DELETE_IMPLICITLY_OWNED_OBJECTS 0` and `BUILD_WITH_MARCH_NATIVE ON`, as the README requires,
4. builds sparse-gslam with `catkin_make -DCMAKE_BUILD_TYPE=Release`.

The build fails if any step does. The last step checks that the original's `log_runner` program exists.

## 3. Check it

```bash
cd ~/msqto/simulation && bash sparse_gslam_ros/run.sh "ls /opt/sparse-gslam/devel/lib/sparse_gslam"
```

This should list `log_runner`.

## 4. Run the original on one of our flights (offline)

```bash
cd ~/msqto/simulation && bash sparse_gslam_ros/run_offline.sh logs/flight_waypoints_<time>.csv --world worlds/rooms.sdf
```

This does three things:
1. `tools/gslam_original.py prepare` converts the flight into `logs/gslam/<stem>/<stem>.log`, in the Carmen `FLASER` format that the original's `log_runner` already reads.
2. Runs the original's `log_runner`, unchanged, in the container (`offline.launch`, `config/*.yaml`). It writes `<stem>.result`: the corrected pose for every frame.
3. `tools/gslam_original.py score` compares that result with Gazebo's truth, odometry, and the estimator flown on. It plots the **error** against time in `<stem>_compare.png`.

**Where the frames come from**
- Flights since 4 Dec 2026 with `--estimator graphslam` also write `<log>_frames.csv`: exactly what our SLAM was fed.
- Older flights don't have that file. For those, `--world` re-creates the ToF frames by ray-casting the world from Gazebo's true pose (with 1 cm noise, like Gazebo's sensor).

**Our parameters for the original** are in `config/slam.yaml`. Their meaning is documented in the original's `datasets/slam_config_example.yaml`. Note that the original has no right-angle (Manhattan) prior; that was our addition.

## 5. Fly on the original, live (Gazebo)

The original only ships an offline runner. `msqto_live/live_runner.cpp` is our adapter: an extra package in the same catkin workspace, built into the image. It makes **the same calls as the original's `log_runner`, in the same order**, on the unchanged library. The only differences are where the frames come from and where the corrected pose goes:

| Direction | Address | Contents |
|---|---|---|
| frames in | `tcp://localhost:5600` (ZeroMQ PULL) | time, odometry x / y / yaw, 24 ranges |
| poses out | `tcp://localhost:5601` (ZeroMQ PUB) | time, the original's corrected x / y / yaw for that frame, then its keyframe count, accepted loop closures and the last keyframe the pose graph was optimised up to (logged as `slam_kf`, `slam_loops`, `slam_opt`; `tools/plot_fused.py` prints them) |

On the flight side, `fly.py --estimator graphslam-original` (`msqto_sim/slam_original.py`) works like `--estimator graphslam`, except that the correction comes from the original instead of our Python port.

**Once:** rebuild the image (only the new adapter layer is built, so it takes a minute), and install ZeroMQ for Python on the host:

```bash
cd ~/msqto/simulation && bash sparse_gslam_ros/build.sh
```
```bash
sudo apt install -y python3-zmq
```

**Each flight** uses four terminals:
1. `bash scripts/start_betaflight.sh`
2. `bash scripts/start_gazebo.sh rooms`
3. Start the original, live, and leave it running:
   ```bash
   bash sparse_gslam_ros/run_live.sh
   ```
4. Fly:
   ```bash
   /usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original
   ```

Then plot as usual with `tools/plot_slam.py`.
- **Restart terminal 3 before every flight**, because its graph starts empty.
- If it isn't running, the flight carries on using odometry only, and prints a warning after 10 s.

## 6. SoMaSLAM: the original + soft Manhattan-world constraints

[SoMaSLAM](https://github.com/ugrm/somaslam) (Han, Hu, Yang, Kim, Kim, *IEEE RA-L* 2025, MIT licence) is the original sparse-gslam code base with one addition: soft constraints between line landmarks that are nearly parallel or perpendicular. That's the straight-walls (Manhattan) prior our Python port had, done inside the graph. It was evaluated on a Crazyflie with sparse ToF range sensors. Same dependencies, same classes, same `log_runner`, so this folder builds it the same way, unchanged, as a second image (`msqto/somaslam:0d609e7`), and our live adapter compiles against it as is.

`SLAM=somaslam` in front of any of the scripts selects it. Its parameters are `config/somaslam.yaml`: `slam.yaml` plus the seven landmark-landmark parameters SoMaSLAM requires, starting from its own small-scale config. Results go to `logs/somaslam/<stem>/`, so the original's results in `logs/gslam/` are kept.

```bash
SLAM=somaslam bash sparse_gslam_ros/build.sh          # once; reuses the original's cached layers
SLAM=somaslam bash sparse_gslam_ros/run_offline.sh logs/flight_waypoints_20261204_230023.csv
bash sparse_gslam_ros/run_offline.sh logs/flight_waypoints_20261204_230023.csv    # the original, same flight
SLAM=somaslam python3 tools/gslam_sweep.py           # round 3: its Manhattan parameters on the 4 Dec flights
SLAM=somaslam bash sparse_gslam_ros/run_live.sh       # live, instead of run_live.sh
```

## How our data gets in

The original reads, for each step: a time, an odometry pose (x, y, yaw), and a ring of range readings (a sparse "laser scan"). Our 4 sensors × 4 zone columns fit a 32-beam ring exactly: 11.25° spacing, with the 16 beams between sensors left empty.
1. **Offline:** convert our flight CSVs into a log format the original already reads, and run its own `log_runner` on them. No code of ours inside the container.
2. **Live:** a small adapter that calls the unchanged library the same way `log_runner` does, fed from our flight code through rosbridge (websocket) or ZeroMQ. The corrected pose comes back on `/corrected_pose`.
