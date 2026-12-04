#!/usr/bin/env python3
"""ZeroMQ <-> ROS 2 bridge for the MSQTO flight code (ours; the ROS packages are unchanged).

  in   PULL tcp://*:5610   raw IMU, '<7d': sim time t, gyro x y z (rad/s), accel x y z (m/s^2),
                           body frame FLU (= ROS base_link), as Gazebo's IMU sensor gives them
       -> imu/data_raw (sensor_msgs/Imu)  -> imu_filter_madgwick -> imu/data
                                          -> robot_localization ekf -> odometry/filtered
  out  PUB  tcp://*:5611   '<9d': t of the latest IMU sample, roll, pitch (imu/data), yaw, yaw
                           rate, x, y, vx, vy (odometry/filtered); angles in rad, ROS conventions
                           (+roll right side down, +pitch nose down, +yaw counter-clockwise)

Messages are stamped with this node's clock when they arrive (the IMU latency over
localhost is well under a millisecond); fly.py keeps its own (simulation) time.
"""
import math
import struct

import rclpy
import zmq
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


def euler(q):
    """roll, pitch, yaw (rad) of a geometry_msgs quaternion (ZYX)."""
    w, x, y, z = q.w, q.x, q.y, q.z
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class Bridge(Node):
    def __init__(self):
        super().__init__('msqto_bridge')
        self.pub_imu = self.create_publisher(Imu, 'imu/data_raw', 50)
        self.create_subscription(Imu, 'imu/data', self.on_orientation, 50)
        self.create_subscription(Odometry, 'odometry/filtered', self.on_odometry, 50)
        ctx = zmq.Context.instance()
        self.pull = ctx.socket(zmq.PULL)
        self.pull.bind('tcp://*:5610')
        self.out = ctx.socket(zmq.PUB)
        self.out.bind('tcp://*:5611')
        self.t_sim = None
        self.roll_pitch = None
        self.count = 0
        self.create_timer(0.002, self.poll)
        self.get_logger().info('msqto_bridge: IMU in on tcp 5610, attitude/odometry out on tcp 5611')

    def poll(self):
        while True:
            try:
                data = self.pull.recv(zmq.NOBLOCK)
            except zmq.Again:
                return
            if len(data) != 56:
                continue
            t, gx, gy, gz, ax, ay, az = struct.unpack('<7d', data)
            m = Imu()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            m.orientation_covariance[0] = -1.0          # no orientation in the raw message
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx, gy, gz
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax, ay, az
            for i in (0, 4, 8):
                m.angular_velocity_covariance[i] = 0.0012 ** 2
                m.linear_acceleration_covariance[i] = 0.02 ** 2
            self.pub_imu.publish(m)
            self.t_sim = t
            self.count += 1
            if self.count % 2000 == 0:
                self.get_logger().info(f'{self.count} IMU samples (sim t {t:.1f} s)')

    def on_orientation(self, msg):
        roll, pitch, _ = euler(msg.orientation)
        self.roll_pitch = (roll, pitch)

    def on_odometry(self, msg):
        if self.t_sim is None or self.roll_pitch is None:
            return
        _, _, yaw = euler(msg.pose.pose.orientation)
        tw = msg.twist.twist
        self.out.send(struct.pack('<9d', self.t_sim, *self.roll_pitch, yaw, tw.angular.z,
                                  msg.pose.pose.position.x, msg.pose.pose.position.y,
                                  tw.linear.x, tw.linear.y), zmq.NOBLOCK)


def main():
    rclpy.init()
    rclpy.spin(Bridge())


if __name__ == '__main__':
    main()
