#!/usr/bin/env python3

import math
import copy
from collections import deque
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, PointCloud2, PointField, Imu
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation


class LivoxCloudToScan(Node):
    """Project a horizontal band of a Livox PointCloud2 into LaserScan."""

    def __init__(self):
        super().__init__('livox_cloud_to_scan')
        self.declare_parameter('min_height', -0.30)
        self.declare_parameter('max_height', 0.30)
        self.declare_parameter('range_min', 0.10)
        self.declare_parameter('range_max', 12.0)
        self.declare_parameter('angle_increment', 0.005)
        self.declare_parameter('scan_time', 0.10)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.declare_parameter('level_scan', False)
        self.declare_parameter('body_height', 0.93)
        self.declare_parameter('rear_axle_offset', [-0.3395, 0.0, -0.7969])
        self.attitude_tf = TransformBroadcaster(self)
        self.attitudes = deque(maxlen=600)
        self.create_subscription(Imu, '/imu/data', self.imu_callback, sensor_qos)
        self.declare_parameter('self_filter', False)
        self.declare_parameter('body_bounds', [-0.78, 0.77, -0.50, 0.50, -0.90, 0.09])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.filtered_pub = self.create_publisher(PointCloud2, '/livox/points_filtered', sensor_qos)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', sensor_qos)
        cloud_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/livox/points', self.cloud_callback, cloud_qos
        )
        self.get_logger().info('Livox PointCloud2 to LaserScan projection active.')

    def imu_callback(self, msg):
        q = msg.orientation
        if msg.orientation_covariance[0] < 0:
            return
        quat = np.array([q.x, q.y, q.z, q.w])
        if not np.isfinite(quat).all() or np.linalg.norm(quat) < .9:
            return
        try:
            tr = self.tf_buffer.lookup_transform(
                'base_link', msg.header.frame_id, rclpy.time.Time()).transform.rotation
            sensor_in_base = Rotation.from_quat([tr.x,tr.y,tr.z,tr.w])
        except Exception:
            return
        body_attitude = Rotation.from_quat(quat) * sensor_in_base.inv()
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.attitudes.append((t, body_attitude.as_quat()))
        yaw = body_attitude.as_euler('xyz')[2]
        tilt = Rotation.from_euler('z', -yaw) * body_attitude
        body_tf = TransformStamped()
        body_tf.header = copy.deepcopy(msg.header)
        body_tf.header.frame_id = 'base_footprint'
        body_tf.child_frame_id = 'base_link'
        body_tf.transform.translation.z = float(self.get_parameter('body_height').value)
        q = tilt.as_quat()
        body_tf.transform.rotation.x, body_tf.transform.rotation.y, body_tf.transform.rotation.z, body_tf.transform.rotation.w = map(float, q)
        rear_tf = TransformStamped()
        rear_tf.header = copy.deepcopy(body_tf.header)
        rear_tf.header.frame_id = 'rear_axle'
        rear_tf.child_frame_id = 'base_footprint'
        rear = tilt.apply(self.get_parameter('rear_axle_offset').value)
        rear_tf.transform.translation.x = float(-rear[0])
        rear_tf.transform.translation.y = float(-rear[1])
        rear_tf.transform.rotation.w = 1.0
        self.attitude_tf.sendTransform([body_tf,rear_tf])

    def cloud_callback(self, cloud):
        if cloud.width == 0 or cloud.height == 0:
            return
        fields = {field.name: field for field in cloud.fields}
        if not all(name in fields and fields[name].datatype == PointField.FLOAT32
                   for name in ('x', 'y', 'z')):
            self.get_logger().error('PointCloud2 requires float32 x/y/z fields.')
            return

        min_height = float(self.get_parameter('min_height').value)
        max_height = float(self.get_parameter('max_height').value)
        range_min = float(self.get_parameter('range_min').value)
        range_max = float(self.get_parameter('range_max').value)
        increment = float(self.get_parameter('angle_increment').value)
        angle_min = -math.pi
        angle_max = math.pi
        sample_count = int(math.ceil((angle_max - angle_min) / increment))
        ranges = np.full(sample_count, np.inf, dtype=np.float32)
        endian = '>' if cloud.is_bigendian else '<'
        point_type = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': [endian + 'f4'] * 3,
            'offsets': [fields[name].offset for name in ('x', 'y', 'z')],
            'itemsize': cloud.point_step,
        })
        points = np.ndarray(
            shape=(cloud.height, cloud.width), dtype=point_type,
            buffer=cloud.data, strides=(cloud.row_step, cloud.point_step),
        )
        x, y, z = (points[name].ravel() for name in ('x', 'y', 'z'))
        keep = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if self.get_parameter('self_filter').value:
            try:
                transform = self.tf_buffer.lookup_transform(
                    'base_link', cloud.header.frame_id, rclpy.time.Time()).transform
            except Exception:
                # Wait for the fixed sensor transform before exposing self returns.
                return
            q, t = transform.rotation, transform.translation
            xyz = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(
                np.column_stack([x, y, z])) + [t.x, t.y, t.z]
            lo_x, hi_x, lo_y, hi_y, lo_z, hi_z = self.get_parameter('body_bounds').value
            inside = ((xyz[:, 0] >= lo_x) & (xyz[:, 0] <= hi_x)
                      & (xyz[:, 1] >= lo_y) & (xyz[:, 1] <= hi_y)
                      & (xyz[:, 2] >= lo_z) & (xyz[:, 2] <= hi_z))
            keep &= ~inside
        # Preserve every original field and byte offset for downstream LIO.
        raw = np.ndarray((cloud.height, cloud.width), dtype=f'V{cloud.point_step}',
                         buffer=cloud.data, strides=(cloud.row_step, cloud.point_step))
        filtered = copy.copy(cloud)
        filtered.height, filtered.width = 1, int(keep.sum())
        filtered.row_step = filtered.width * cloud.point_step
        filtered.data = raw.ravel()[keep].tobytes()
        filtered.is_dense = True
        self.filtered_pub.publish(filtered)

        scan_frame = cloud.header.frame_id
        if self.get_parameter('level_scan').value:
            stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
            available = [(abs(t-stamp), q) for t, q in self.attitudes]
            if not available:
                return
            age, quat = min(available, key=lambda v: v[0])
            if age > .05:
                return
            # External cloud remains in its physical sensor frame for LIO.
            # Navigation base_link is planar in estimator_adapter and the EKF.
            imu_rotation = Rotation.from_quat(quat)
            yaw = imu_rotation.as_euler('xyz')[2]
            level = Rotation.from_euler('z', -yaw) * imu_rotation
            try:
                tr = self.tf_buffer.lookup_transform(
                    'base_link', cloud.header.frame_id, rclpy.time.Time()).transform
            except Exception:
                return
            q, t = tr.rotation, tr.translation
            body = Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(
                np.column_stack([x,y,z])) + [t.x,t.y,t.z]
            leveled = level.apply(body)
            sensor_origin = level.apply([t.x,t.y,t.z])
            height = float(self.get_parameter('body_height').value)
            leveled[:,2] += height
            sensor_origin[2] += height
            x,y = (leveled[:,:2]-sensor_origin[:2]).T
            z = leveled[:,2]
            scan_frame = 'livox_stabilized'
            nav_tf = TransformStamped()
            nav_tf.header = copy.deepcopy(cloud.header)
            nav_tf.header.frame_id = 'base_footprint'
            nav_tf.child_frame_id = scan_frame
            nav_tf.transform.translation.x, nav_tf.transform.translation.y, nav_tf.transform.translation.z = map(float,sensor_origin)
            nav_tf.transform.rotation.w = 1.0
            self.attitude_tf.sendTransform(nav_tf)
        distance = np.hypot(x, y)
        valid = (keep
                 & (z >= min_height) & (z <= max_height)
                 & (distance >= range_min) & (distance <= range_max))
        indices = ((np.arctan2(y[valid], x[valid]) - angle_min) / increment).astype(int)
        inside = (indices >= 0) & (indices < sample_count)
        np.minimum.at(ranges, indices[inside], distance[valid][inside])

        scan = LaserScan()
        scan.header = copy.deepcopy(cloud.header)
        scan.header.frame_id = scan_frame
        scan.angle_min = angle_min
        scan.angle_max = angle_min + (sample_count - 1) * increment
        scan.angle_increment = increment
        scan.time_increment = 0.0
        scan.scan_time = float(self.get_parameter('scan_time').value)
        scan.range_min = range_min
        scan.range_max = range_max
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = LivoxCloudToScan()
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
