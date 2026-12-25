#!/usr/bin/env python3

import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TeleopGui(Node):
    def __init__(self):
        super().__init__('legged_robot_teleop_gui')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.window = tk.Tk()
        self.window.title('Legged Robot Ackermann Teleop')
        self.window.geometry('520x330')
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.window.bind('<Escape>', lambda _event: self.close())
        self.closing = False
        self.after_id = None

        tk.Label(
            self.window,
            text='Legged Robot Teleop',
            font=('Sans', 16, 'bold'),
        ).pack(pady=(12, 4))
        tk.Label(
            self.window,
            text='Kéo đồng thời vận tốc và góc lái; Ackermann không quay tại chỗ.',
        ).pack(pady=(0, 10))

        self.linear = tk.DoubleVar(value=0.0)
        self.angular = tk.DoubleVar(value=0.0)

        tk.Scale(
            self.window,
            label='Linear X (m/s)',
            variable=self.linear,
            from_=-0.80,
            to=0.80,
            resolution=0.01,
            orient=tk.HORIZONTAL,
            length=450,
        ).pack()
        tk.Scale(
            self.window,
            label='Angular Z (rad/s): trái (+), phải (-)',
            variable=self.angular,
            from_=-0.60,
            to=0.60,
            resolution=0.01,
            orient=tk.HORIZONTAL,
            length=450,
        ).pack()

        buttons = tk.Frame(self.window)
        buttons.pack(pady=14)
        tk.Button(
            buttons,
            text='STOP',
            command=self.stop,
            bg='#d32f2f',
            fg='white',
            font=('Sans', 13, 'bold'),
            width=12,
        ).pack(side=tk.LEFT, padx=8)
        tk.Button(
            buttons,
            text='Center steering',
            command=lambda: self.angular.set(0.0),
            width=14,
        ).pack(side=tk.LEFT, padx=8)
        tk.Button(
            buttons,
            text='QUIT',
            command=self.close,
            width=10,
        ).pack(side=tk.LEFT, padx=8)

        self.publish_command()

    def publish_command(self):
        if self.closing or not rclpy.ok():
            return
        message = Twist()
        message.linear.x = float(self.linear.get())
        message.angular.z = float(self.angular.get())
        self.publisher.publish(message)
        rclpy.spin_once(self, timeout_sec=0.0)
        self.after_id = self.window.after(100, self.publish_command)

    def stop(self):
        self.linear.set(0.0)
        self.angular.set(0.0)
        self.publisher.publish(Twist())

    def close(self):
        if self.closing:
            return
        self.closing = True
        self.publisher.publish(Twist())
        if self.after_id is not None:
            self.window.after_cancel(self.after_id)
        self.window.quit()
        self.window.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopGui()
    try:
        node.window.mainloop()
    except KeyboardInterrupt:
        node.close()
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
