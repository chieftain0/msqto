#!/usr/bin/env bash
# Start imu_filter_madgwick + robot_localization + the ZeroMQ bridge (ROS 2 Jazzy, Docker),
# for  fly.py ... --attitude ros2 . Raw IMU in on localhost:5610, attitude and odometry out
# on localhost:5611. Leave it running in its own terminal (Ctrl-C stops it); restart it
# before each flight so the filters start fresh. Low priority, at most 1 core: Gazebo and
# Betaflight SITL must keep real time.
# The parameters (config/), the launch file and the bridge are mounted from the repo, so
# changing them needs no rebuild.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
exec docker run --rm -it --network host --cpus "${ROS2_CPUS:-1}" -v "$here/config":/opt/msqto/config:ro \
    -v "$here/msqto_bridge.py":/opt/msqto/msqto_bridge.py:ro \
    -v "$here/localization.launch.py":/opt/msqto/localization.launch.py:ro \
    msqto/ros2-localization:jazzy bash -c "
    source /opt/ros/jazzy/setup.bash
    exec nice -n 10 ros2 launch /opt/msqto/localization.launch.py"
