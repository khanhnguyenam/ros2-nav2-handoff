#!/usr/bin/env python3
"""Persist stamped measurements. No latest-pose pairing and no truth to estimators."""
import csv
import json
import os
import time
import numpy as np
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, Path as NavPath, OccupancyGrid
from geometry_msgs.msg import PoseStamped, Twist
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2, Imu
from rosgraph_msgs.msg import Clock


def sec(stamp): return stamp.sec + stamp.nanosec * 1e-9


class Recorder(Node):
    def __init__(self):
        super().__init__('benchmark_recorder')
        self.declare_parameter('output_dir', '')
        path = self.get_parameter('output_dir').value
        if not path: raise ValueError('output_dir is required')
        self.path = Path(path); self.path.mkdir(parents=True, exist_ok=True)
        self.stream = open(self.path/'measurements.jsonl', 'x', buffering=1)
        self.clock = None
        self.map_clouds = {}
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'clock',sec(m.clock)),qos_profile_sensor_data)
        self.create_subscription(PoseStamped,'/benchmark/ground_truth',lambda m:self.pose('truth',m.header,m.pose),100)
        for topic, kind in [('/odom/raw','raw'),('/odometry/filtered','estimate'),('/benchmark/upstream_odom','native'),
                            ('/lio_sam/mapping/odometry','lio_mapping')]:
            self.create_subscription(Odometry,topic,lambda m,k=kind:self.pose(k,m.header,m.pose.pose),qos_profile_sensor_data)
        self.create_subscription(TFMessage,'/tf',self.transforms,100)
        self.create_subscription(NavPath,'/plan',self.plan,10)
        self.create_subscription(Twist,'/cmd_vel',self.command,10)
        self.create_subscription(PointCloud2,'/benchmark/points',self.cloud,qos_profile_sensor_data)
        for topic in ('/cloud_registered','/kiss/local_map','/lio_sam/mapping/map_global'):
            self.create_subscription(PointCloud2,topic,lambda m,k=topic:self.map_clouds.__setitem__(k,m),qos_profile_sensor_data)
        self.create_subscription(Imu,'/imu/data',lambda m:self.write('imu',stamp=sec(m.header.stamp),frame=m.header.frame_id),qos_profile_sensor_data)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid,'/map',self.map,qos)
        self.write('start',pid=os.getpid())

    def write(self, kind, **data):
        self.stream.write(json.dumps(dict(kind=kind,arrival_wall=time.monotonic(),arrival_sim=self.clock,**data))+'\n')

    def pose(self,kind,header,pose):
        p,q=pose.position,pose.orientation
        self.write(kind,stamp=sec(header.stamp),frame=header.frame_id,p=[p.x,p.y,p.z],q=[q.x,q.y,q.z,q.w])

    def transforms(self,msg):
        for t in msg.transforms:
            if t.header.frame_id.lstrip('/')=='map' and t.child_frame_id.lstrip('/')=='odom':
                p,q=t.transform.translation,t.transform.rotation
                self.write('map_odom',stamp=sec(t.header.stamp),frame='map',p=[p.x,p.y,p.z],q=[q.x,q.y,q.z,q.w])

    def plan(self,msg):
        self.write('plan',stamp=sec(msg.header.stamp),frame=msg.header.frame_id,points=[[p.pose.position.x,p.pose.position.y] for p in msg.poses])

    def cloud(self,msg):
        fields={f.name:f for f in msg.fields};end=sec(msg.header.stamp)
        if 'time' in fields and msg.width:
            dtype=np.dtype({'names':['time'],'formats':[('>' if msg.is_bigendian else '<')+'f4'],
                            'offsets':[fields['time'].offset],'itemsize':msg.point_step})
            a=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
            end+=float(a['time'].max())
        self.write('cloud',stamp=sec(msg.header.stamp),end_stamp=end,frame=msg.header.frame_id,points=msg.width*msg.height)

    def command(self,msg): self.write('command',v=msg.linear.x,w=msg.angular.z)

    def map(self,msg):
        # Occupancy snapshots are small in this world; preserve geometry, not only a count.
        p=msg.info.origin
        self.write('map',stamp=sec(msg.header.stamp),width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution,
                   origin=[p.position.x,p.position.y,p.orientation.z,p.orientation.w],data=list(msg.data))

    def destroy_node(self):
        for topic,cloud in self.map_clouds.items():
            name=topic.strip('/').replace('/','_')
            (self.path/(name+'.bin')).write_bytes(bytes(cloud.data))
            info={'topic':topic,'stamp':sec(cloud.header.stamp),'frame':cloud.header.frame_id,'width':cloud.width,'height':cloud.height,'point_step':cloud.point_step,'row_step':cloud.row_step,'is_bigendian':cloud.is_bigendian,'fields':[{'name':f.name,'offset':f.offset,'datatype':f.datatype,'count':f.count} for f in cloud.fields]}
            (self.path/(name+'.json')).write_text(json.dumps(info,indent=2))
        self.write('stop'); self.stream.close()
        return super().destroy_node()


def main():
    rclpy.init(); node=Recorder()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
