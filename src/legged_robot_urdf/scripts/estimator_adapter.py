#!/usr/bin/env python3
"""Normalize an upstream odometry pose to base_link; own the odom TF once.

Raw upstream TF is remapped to /benchmark/upstream_tf and never used as truth.
First base pose defines the local origin. Twist is computed in child frame
from consecutive stamped base poses; upstream twist conventions differ.
"""
import copy
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class Adapter(Node):
    def __init__(self):
        super().__init__('estimator_adapter')
        self.declare_parameter('input_topic', '/benchmark/upstream_odom')
        self.declare_parameter('body_offset', [0.,0.,0.])  # base -> upstream body
        self.declare_parameter('stamp_at_scan_end',False)
        self.scan_ends={}
        self.pending=[]
        self.create_subscription(PointCloud2,'/benchmark/points',self.cloud,qos_profile_sensor_data)
        self.create_timer(.02,self.flush)
        self.offset = np.array(self.get_parameter('body_offset').value)
        self.origin = self.previous = None
        self.prediction = None
        self.predict_mapping = self.declare_parameter('predict_mapping', False).value
        if self.predict_mapping:
            self.create_timer(.05, self.predict)
        self.pub = self.create_publisher(Odometry, '/odometry/filtered', 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.get_parameter('input_topic').value, self.receive, qos_profile_sensor_data)

    def cloud(self,msg):
        fields={f.name:f for f in msg.fields}
        if 'time' not in fields or not msg.width:return
        dt=np.dtype({'names':['time'],'formats':[('>' if msg.is_bigendian else '<')+'f4'],
                     'offsets':[fields['time'].offset],'itemsize':msg.point_step})
        points=np.ndarray((msg.height,msg.width),dtype=dt,buffer=msg.data,strides=(msg.row_step,msg.point_step))
        key=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        self.scan_ends[key]=key+int(round(float(points['time'].max())*1e9))
        if len(self.scan_ends)>1000:del self.scan_ends[min(self.scan_ends)]

    def receive(self,m):
        if self.get_parameter('stamp_at_scan_end').value:
            self.pending.append((time.monotonic(),copy.deepcopy(m)))
            self.flush()
        else:self.publish(m)

    def flush(self):
        remaining=[]
        for arrival,m in self.pending:
            key=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
            if key not in self.scan_ends:
                if time.monotonic()-arrival<2.:remaining.append((arrival,m))
                else:self.get_logger().error('No acquisition timing for upstream odometry; sample rejected')
                continue
            end=self.scan_ends[key];m.header.stamp.sec=end//1000000000;m.header.stamp.nanosec=end%1000000000
            self.publish(m)
        self.pending=remaining

    def publish(self, m):
        q = m.pose.pose.orientation
        r = Rotation.from_quat([q.x,q.y,q.z,q.w])
        p = m.pose.pose.position
        position = np.array([p.x,p.y,p.z]) - r.apply(self.offset)
        position += r.apply([-.3395, 0., -.7969])
        if self.origin is None: self.origin = (position.copy(), r)
        pos = self.origin[1].inv().apply(position - self.origin[0])
        rot = self.origin[1].inv() * r
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        out = copy.deepcopy(m)
        out.header.frame_id, out.child_frame_id = 'odom', 'rear_axle'
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = map(float,pos)
        quat = rot.as_quat()
        out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z, out.pose.pose.orientation.w = map(float,quat)
        # Baseline is planar. Publish planar TF without altering native recording.
        if self.previous:
            t, pp, rr = self.previous
            if stamp <= t: return
            v = rot.inv().apply(pos-pp)/(stamp-t)
            w = (rr.inv()*rot).as_rotvec()/(stamp-t)
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float,v)
            out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = map(float,w)
        if self.predict_mapping:
            if self.previous and stamp-t <= .45:
                self.prediction = (out, pos, rot, (pos-pp)/(stamp-t), w[2])
            else:
                self.prediction = None
        self.previous = (stamp, pos, rot)
        if self.predict_mapping:
            return
        self.broadcast(out, pos, rot)

    def predict(self):
        # Only extrapolate recent scan pairs. Preserve original native stamps.
        if self.prediction is None:
            return
        sample, pos, rot, velocity, yaw_rate = self.prediction
        now = self.get_clock().now()
        age = now.nanoseconds * 1e-9 - self.previous[0]
        if not 0 <= age <= .6:
            return
        out = copy.deepcopy(sample)
        out.header.stamp = now.to_msg()
        self.broadcast(out, pos + age * velocity, rot * Rotation.from_euler('z', age * yaw_rate))

    def broadcast(self, out, pos, rot):
        out.pose.pose.position.x, out.pose.pose.position.y = map(float, pos[:2])
        transform = TransformStamped()
        transform.header = copy.deepcopy(out.header)
        transform.child_frame_id = 'rear_axle'
        transform.transform.translation.x = float(pos[0]); transform.transform.translation.y = float(pos[1])
        # Nav2 uses 2D projection; evaluate 3D native outputs separately.
        yaw = rot.as_euler('xyz')[2]
        planar = Rotation.from_euler('z',yaw).as_quat()
        transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w = map(float,planar)
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation = copy.deepcopy(transform.transform.rotation)
        self.pub.publish(out)
        self.tf.sendTransform(transform)


def main():
    rclpy.init(); node=Adapter()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
