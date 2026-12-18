#!/usr/bin/env python3
"""Two-snapshot simulated sweep; every point time is an actual acquisition time.

The GPU lidar is instantaneous. Take alternating azimuth halves from two
successive packets. This is a coarse simulated scanner, NOT a Livox Mid-360.
All estimators must use this same output. No ground truth is used here.
"""
import copy
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class BenchmarkCloud(Node):
    def __init__(self):
        super().__init__('benchmark_cloud')
        self.previous = None
        self.publisher = self.create_publisher(PointCloud2, '/benchmark/points', 5)
        self.create_subscription(PointCloud2, '/livox/points', self.receive, qos_profile_sensor_data)

    @staticmethod
    def unpack(msg, half):
        fields = {f.name: f for f in msg.fields}
        if not all(k in fields and fields[k].datatype == PointField.FLOAT32 for k in ('x', 'y', 'z')):
            raise ValueError('float32 XYZ required')
        dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': [('>' if msg.is_bigendian else '<') + 'f4'] * 3,
                          'offsets': [fields[k].offset for k in ('x', 'y', 'z')], 'itemsize': msg.point_step})
        a = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                       strides=(msg.row_step, msg.point_step))
        xyz = np.column_stack([a[k].ravel() for k in ('x', 'y', 'z')])
        angle = np.arctan2(xyz[:, 1], xyz[:, 0])
        valid = np.isfinite(xyz).all(axis=1) & ((angle < 0) if half == 0 else (angle >= 0))
        xyz = xyz[valid]
        output = np.zeros(len(xyz), dtype=np.dtype({'names': ['x','y','z','intensity','ring','time'],
                          'formats': ['<f4','<f4','<f4','<f4','<u2','<f4'],
                          'offsets': [0,4,8,12,16,20], 'itemsize': 24}))
        for i, key in enumerate(('x','y','z')): output[key] = xyz[:, i]
        elevation = np.arctan2(xyz[:,2], np.hypot(xyz[:,0], xyz[:,1]))
        output['ring'] = np.clip(np.rint((elevation + .12217305) / ( .90757121 + .12217305) * 15), 0, 15).astype(np.uint16)
        return output

    def receive(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.previous is None:
            self.previous = msg
            return
        old = self.previous
        self.previous = msg
        start = old.header.stamp.sec + old.header.stamp.nanosec * 1e-9
        if not 0 < stamp - start < .5:
            self.previous = msg
            return
        try:
            first, second = self.unpack(old, 0), self.unpack(msg, 1)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        if not len(first) or not len(second):
            return
        second['time'] = stamp - start
        # concatenate may repack structured fields and silently remove padding.
        points = np.empty(len(first)+len(second), dtype=first.dtype)
        points[:len(first)] = first
        points[len(first):] = second
        if not len(points): return
        out = PointCloud2()
        out.header = copy.deepcopy(old.header)
        out.height, out.width = 1, len(points)
        out.fields = [PointField(name=k, offset=o, datatype=d, count=1) for k,o,d in
                      [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('ring',16,4),('time',20,7)]]
        out.point_step = 24
        out.row_step = out.point_step * out.width
        out.is_dense = True
        out.data = points.tobytes()
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = BenchmarkCloud()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
