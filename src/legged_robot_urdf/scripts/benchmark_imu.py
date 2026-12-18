#!/usr/bin/env python3
"""Decimate 1 kHz Gazebo IMU samples before injecting seeded noise at 100 Hz."""

import copy
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class Sensor(Node):
    def __init__(self):
        super().__init__("benchmark_imu")
        for name, value in [
            ("seed", 7),
            ("gyro_std", 0.0),
            ("accel_std", 0.0),
            ("gyro_bias_walk", 0.0),
            ("accel_bias_walk", 0.0),
        ]:
            self.declare_parameter(name, value)
        self.rng = np.random.default_rng(self.get_parameter("seed").value)
        self.gb = np.zeros(3)
        self.ab = np.zeros(3)
        self.last = None
        self.window = []
        self.pub = self.create_publisher(Imu, "/benchmark/imu", 10)
        self.create_subscription(
            Imu, "/imu/data", self.receive, QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        )

    def receive(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and t <= self.last:
            return
        # Integrate all ten physics ticks before decimation to 100 Hz.
        if self.window and t <= self.window[-1][0]:
            return
        if self.window and abs(t - self.window[-1][0] - 0.001) > 1e-6:
            self.window.clear()
        a = msg.linear_acceleration
        w = msg.angular_velocity
        self.window.append((t, (a.x, a.y, a.z, w.x, w.y, w.z)))
        if len(self.window) < 10:
            return
        mean = np.mean([v for _, v in self.window], axis=0)
        self.window.clear()
        a.x, a.y, a.z, w.x, w.y, w.z = map(float, mean)
        dt = 0.0 if self.last is None else t - self.last
        self.last = t
        get = lambda n: float(self.get_parameter(n).value)
        self.gb += self.rng.normal(0, get("gyro_bias_walk") * np.sqrt(dt), 3)
        self.ab += self.rng.normal(0, get("accel_bias_walk") * np.sqrt(dt), 3)
        m = copy.deepcopy(msg)
        for key, std, bias in [
            ("angular_velocity", get("gyro_std"), self.gb),
            ("linear_acceleration", get("accel_std"), self.ab),
        ]:
            v = getattr(m, key)
            values = np.array([v.x, v.y, v.z]) + bias + self.rng.normal(0, std, 3)
            v.x, v.y, v.z = map(float, values)
            cov = getattr(m, key + "_covariance")
            for index in (0, 4, 8):
                cov[index] = max(std**2, 1e-6)
        # Roll/pitch initialization remains ideal in this simulator; declare this
        # assumption in reports. Never claim a calibrated real IMU benchmark.
        self.pub.publish(m)


def main():
    rclpy.init()
    n = Sensor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
