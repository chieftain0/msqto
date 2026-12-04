# ROS 2 Jazzy with the standard localization packages, from apt, unchanged:
#   imu_filter_madgwick  raw gyro + accelerometer -> orientation  (imu/data_raw -> imu/data)
#   robot_localization   EKF fusing the IMU (and, in step B, ICP odometry) -> odometry/filtered
# plus msqto_bridge.py (ours): ZeroMQ <-> ROS 2 topics, so fly.py on the host needs no ROS.
#
#   build:  bash ros2_localization/build.sh
#   run:    bash ros2_localization/run.sh        (see README.md)
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-robot-localization ros-jazzy-imu-filter-madgwick python3-zmq \
    && rm -rf /var/lib/apt/lists/*

# Step B candidate: MOLA LiDAR odometry (ICP: mp2p_icp), and rosbag2 (mcap) to replay our
# recorded ToF frames into it offline (mola/). From apt, unchanged.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-mola-lidar-odometry ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

COPY msqto_bridge.py localization.launch.py /opt/msqto/
COPY config /opt/msqto/config
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc
WORKDIR /opt/msqto
CMD ["bash"]
