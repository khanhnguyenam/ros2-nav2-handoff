#!/usr/bin/env python3
"""Provide a gyro variance when the simulated IMU does not publish one."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry


class ImuCovariance(Node):
    def __init__(self):
        super().__init__('imu_covariance')
        self.declare_parameter('yaw_rate_variance', 0.0004)
        self.publisher = self.create_publisher(Imu, '/imu/ekf', qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.callback, qos_profile_sensor_data)
        # Gazebo Ackermann odometry is planar even when its child is named base_link.
        self.wheel_publisher = self.create_publisher(Odometry, '/odom/planar', qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom/raw', self.wheel_callback, qos_profile_sensor_data)

    def wheel_callback(self, message):
        message.child_frame_id = 'rear_axle'
        message.twist.twist.linear.y = 0.0
        for i in (0, 7):
            if message.twist.covariance[i] <= 0:
                message.twist.covariance[i] = 0.0025
        self.wheel_publisher.publish(message)

    def callback(self, message):
        variance = float(self.get_parameter('yaw_rate_variance').value)
        if not math.isfinite(variance) or variance <= 0.0:
            self.get_logger().error('yaw_rate_variance must be positive and finite')
            return
        # -1 means angular velocity is unavailable; never invent measurements.
        if message.angular_velocity_covariance[0] == -1.0:
            return
        if message.angular_velocity_covariance[8] <= 0.0:
            message.angular_velocity_covariance[8] = variance
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ImuCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
