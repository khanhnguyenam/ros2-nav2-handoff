"""Closed-loop comparison on a synthetic three-point turn, without Gazebo."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from test_headland import CONFIG, plan


def metrics(samples, points):
    data = np.asarray(samples)
    a = points[:-1, :2]
    u = np.diff(points[:, :2], axis=0)
    r = data[:, None, 1:3] - a
    t = np.clip((r*u).sum(axis=2) / np.maximum((u*u).sum(axis=1), 1e-12), 0, 1)
    error = np.linalg.norm(r - t[:, :, None]*u, axis=2).min(axis=1)
    return data[-1, 0]-data[0, 0], np.sqrt(np.mean(error**2)), error.max()


def run(mode, directory):
    points, _ = plan(2.4)
    params = {k: CONFIG[k] for k in ('controller_server', 'local_costmap')}
    params['local_costmap']['local_costmap']['ros__parameters']['use_sim_time'] = False
    ctrl = params['controller_server']['ros__parameters']
    ctrl.update(use_sim_time=False, odom_topic='/tracking_test/odom')
    ctrl['FollowPath']['tracking'] = mode
    config = directory / 'controller.yaml'
    config.write_text(yaml.safe_dump(params))
    node = rclpy.create_node('tracking_test')
    tf = TransformBroadcaster(node)
    odom = node.create_publisher(Odometry, '/tracking_test/odom', 10)
    scan = node.create_publisher(LaserScan, '/scan', 10)
    samples = []
    x, y, yaw = points[0]
    v = w = 0.
    stamp = time.monotonic()

    def command(msg):
        nonlocal v, w
        v, w = msg.linear.x, msg.angular.z
        samples.append([time.monotonic(), x, y, yaw, v, w])

    def tick():
        nonlocal stamp, x, y, yaw
        now = time.monotonic()
        dt, stamp = now-stamp, now
        x += dt*v*np.cos(yaw)
        y += dt*v*np.sin(yaw)
        yaw += dt*w
        t = TransformStamped()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'rear_axle'
        t.header.stamp = node.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z = float(np.sin(yaw/2))
        t.transform.rotation.w = float(np.cos(yaw/2))
        tf.sendTransform(t)
        msg = Odometry()
        msg.header, msg.child_frame_id = t.header, t.child_frame_id
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
        odom.publish(msg)

    def sense():
        msg = LaserScan()
        msg.header.frame_id = 'rear_axle'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.angle_min, msg.angle_max, msg.angle_increment = -1., 1., .1
        msg.range_min, msg.range_max = .05, 10.
        msg.ranges = [float('inf')]*21
        scan.publish(msg)

    def wait(predicate, timeout=10):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > end or process.poll() is not None:
                raise TimeoutError(mode)
            rclpy.spin_once(node, timeout_sec=.03)

    node.create_subscription(Twist, '/tracking_test/command', command, 10)
    node.create_timer(.02, tick)
    node.create_timer(.1, sense)
    process = subprocess.Popen([
        '/opt/ros/humble/lib/nav2_controller/controller_server', '--ros-args',
        '--params-file', str(config), '-r', 'cmd_vel:=/tracking_test/command'])
    try:
        change = node.create_client(ChangeState, '/controller_server/change_state')
        wait(change.service_is_ready)
        for transition in (1, 3):
            req = ChangeState.Request()
            req.transition.id = transition
            reply = change.call_async(req)
            wait(reply.done)
            assert reply.result().success
        client = ActionClient(node, FollowPath, '/follow_path')
        wait(client.server_is_ready)
        goal = FollowPath.Goal()
        goal.controller_id = 'FollowPath'
        goal.path.header.frame_id = 'odom'
        for px, py, heading in points:
            pose = PoseStamped()
            pose.header = goal.path.header
            pose.pose.position.x, pose.pose.position.y = float(px), float(py)
            pose.pose.orientation.z = float(np.sin(heading/2))
            pose.pose.orientation.w = float(np.cos(heading/2))
            goal.path.poses.append(pose)
        request = client.send_goal_async(goal)
        wait(request.done)
        assert request.result().accepted
        result = request.result().get_result_async()
        wait(result.done, 105)
        assert result.result().status == 4
        assert min(row[4] for row in samples) < -.05
        duration, rms, peak = metrics(samples, points)
        print(f'{mode}  {duration:.2f} s  RMS {rms:.4f} m  peak {peak:.4f} m')
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=6)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['mpc', 'pid', 'rpp'])
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID='193', ROS_LOCALHOST_ONLY='1')
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            run(args.mode, Path(tmp))
    finally:
        rclpy.shutdown()
