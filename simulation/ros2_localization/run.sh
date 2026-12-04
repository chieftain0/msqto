#!/usr/bin/env bash
# Start imu_filter_madgwick + robot_localization + the ZeroMQ bridge (ROS 2 Jazzy, Docker),
# for  fly.py ... --attitude ros2 . Raw IMU in on localhost:5610, attitude and odometry out
# on localhost:5611. Leave it running in its own terminal (Ctrl-C stops it); restart it
# before each flight so the filters start fresh. Low priority, at most 1 core: Gazebo and
# Betaflight SITL must keep real time.
set -euo pipefail
exec docker run --rm -it --network host --cpus "${ROS2_CPUS:-1}" msqto/ros2-localization:jazzy bash -c "
    source /opt/ros/jazzy/setup.bash
    exec nice -n 10 ros2 launch /opt/msqto/localization.launch.py"
