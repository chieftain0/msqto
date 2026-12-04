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

## How our data gets in

The original reads, for each step: a time, an odometry pose (x, y, yaw), and a ring of range readings (a sparse "laser scan"). Our 4 sensors × 4 zone columns fit a 32-beam ring exactly: 11.25° spacing, with the 16 beams between sensors left empty.
1. **Offline:** convert our flight CSVs into a log format the original already reads, and run its own `log_runner` on them. No code of ours inside the container.
2. **Live:** a small adapter that calls the unchanged library the same way `log_runner` does, fed from our flight code through rosbridge (websocket) or ZeroMQ. The corrected pose comes back on `/corrected_pose`.
