#!/usr/bin/env bash
# Start the ORIGINAL sparse-gslam live (Docker), for
#   fly.py ... --estimator graphslam-original
# It listens for frames on localhost:5600 and sends corrected poses on localhost:5601
# (ZeroMQ; the container shares the host network). Leave it running in its own terminal;
# Ctrl-C stops it. Start it before fly.py, and restart it before each flight (its graph
# starts empty).
set -euo pipefail
sim="$(cd "$(dirname "$0")/.." && pwd)"
exec docker run --rm -it --network host --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/.ros \
    -v "$sim":/sim msqto/sparse-gslam:c772618 bash -c "
    source /opt/ros/noetic/setup.bash && source /opt/sparse-gslam/devel/setup.bash
    mkdir -p /tmp/.ros/log
    exec roslaunch /sim/sparse_gslam_ros/live.launch ${SLAM_CONFIG:+config:=/sim/$SLAM_CONFIG}"
