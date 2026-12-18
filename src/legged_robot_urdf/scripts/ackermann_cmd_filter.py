#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from rclpy.node import Node


class AckermannCommandFilter(Node):
    def __init__(self):
        super().__init__('ackermann_cmd_filter')
        self.declare_parameter('minimum_turning_speed', 0.05)
        self.minimum_turning_speed = float(
            self.get_parameter('minimum_turning_speed').value
        )
        self.declare_parameter('minimum_turning_radius', 1.0)
        self.declare_parameter('command_timeout', 0.5)
        self.radius = float(self.get_parameter('minimum_turning_radius').value)
        self.timeout = float(self.get_parameter('command_timeout').value)
        if self.radius <= 0 or self.timeout <= 0:
            raise ValueError('Turning radius and command timeout must be positive')
        self.last_command = None
        self.stopped = True
        self.publisher = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.create_subscription(Twist, '/cmd_vel', self._filter_command, 10)
        self.create_timer(.05, self._watchdog,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            'Ackermann command filter active: in-place turns are disabled '
            f'below {self.minimum_turning_speed:.2f} m/s.'
        )

    def _filter_command(self, command):
        safe_command = Twist()
        self.last_command = time.monotonic()
        self.stopped = False
        if not math.isfinite(command.linear.x) or not math.isfinite(command.angular.z):
            self.publisher.publish(Twist())
            return
        safe_command.linear.x = max(-.4, min(.4, command.linear.x))
        safe_command.angular.z = command.angular.z

        if abs(safe_command.linear.x) < self.minimum_turning_speed:
            safe_command.angular.z = 0.0

        limit = abs(safe_command.linear.x) / self.radius
        safe_command.angular.z = max(-limit, min(limit, safe_command.angular.z))
        self.publisher.publish(safe_command)

    def _watchdog(self):
        if self.last_command is not None and not self.stopped:
            if time.monotonic() - self.last_command > self.timeout:
                self.publisher.publish(Twist())
                self.stopped = True


def main(args=None):
    rclpy.init(args=args)
    node = AckermannCommandFilter()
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
