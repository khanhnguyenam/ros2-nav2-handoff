"""Construct paired GH02 sensor recordings."""

import argparse
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from math import atan2, cos, hypot, pi, sin
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


NOISE = dict(
    seed=7,
    range_m=0.02,
    dropout=0.05,
    gyro_rad_s=0.005,
    accel_m_s2=0.1,
    gyro_walk=0.0002,
    accel_walk=0.003,
    wheel_xy_m=0.01,
    wheel_yaw_rad=0.005,
    wheel_v_m_s=0.02,
)


def noisy_copy(source, destination):
    """Change only the three input streams used by the replay nodes."""
    import json
    import sqlite3
    import shutil
    import numpy as np
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2, Imu
    from nav_msgs.msg import Odometry

    cfg = NOISE
    if destination.exists():
        raise FileExistsError(destination)
    shutil.copytree(source, destination)
    db = next(destination.glob("*.db3"))
    counts = {}
    with sqlite3.connect(db) as conn:
        for n, (topic, kind) in enumerate(
            [("/benchmark/points", PointCloud2), ("/benchmark/imu", Imu), ("/odom/raw", Odometry)]
        ):
            rng = np.random.default_rng([cfg["seed"], n])
            cursor = conn.execute(
                "SELECT messages.id,data FROM messages JOIN topics ON topic_id=topics.id WHERE name=? ORDER BY messages.id",
                (topic,),
            )
            last = None
            bias = np.zeros(6)
            count = 0
            while batch := cursor.fetchmany(64):
                writes = []
                for key, raw in batch:
                    m = deserialize_message(raw, kind)
                    if kind == PointCloud2:
                        if (
                            m.height != 1
                            or m.is_bigendian
                            or [f.offset for f in m.fields[:3]] != [0, 4, 8]
                        ):
                            raise ValueError("Unsupported benchmark cloud layout")
                        packed = np.frombuffer(m.data, np.uint8).reshape(m.width, m.point_step)
                        keep = rng.random(m.width) >= cfg["dropout"]
                        keep[[0, -1]] = True  # Preserve both sweep timestamps.
                        packed = packed[keep]
                        xyz = np.ndarray(
                            (len(packed), 3), "<f4", buffer=packed, strides=(m.point_step, 4)
                        )
                        radii = np.linalg.norm(xyz, axis=1)
                        xyz *= (
                            1
                            + (rng.normal(0, cfg["range_m"], len(xyz)) / np.maximum(0.1, radii))[:, None]
                        )
                        m.width = len(packed)
                        m.row_step = m.width * m.point_step
                        m.data = packed.tobytes()
                    elif kind == Imu:
                        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                        dt = 0 if last is None else max(0, stamp - last)
                        last = stamp
                        bias += (
                            rng.normal(size=6)
                            * np.sqrt(dt)
                            * np.repeat([cfg["gyro_walk"], cfg["accel_walk"]], 3)
                        )
                        for i, (v, sigma) in enumerate(
                            [
                                (m.angular_velocity, cfg["gyro_rad_s"]),
                                (m.linear_acceleration, cfg["accel_m_s2"]),
                            ]
                        ):
                            v.x, v.y, v.z = map(
                                float,
                                np.array([v.x, v.y, v.z])
                                + rng.normal(0, sigma, 3)
                                + bias[i * 3 : i * 3 + 3],
                            )
                    else:
                        pose = m.pose.pose
                        pose.position.x += float(rng.normal(0, cfg["wheel_xy_m"]))
                        pose.position.y += float(rng.normal(0, cfg["wheel_xy_m"]))
                        h = rng.normal(0, cfg["wheel_yaw_rad"]) / 2
                        q = pose.orientation
                        q.x, q.y, q.z, q.w = (
                            cos(h) * q.x - sin(h) * q.y,
                            sin(h) * q.x + cos(h) * q.y,
                            cos(h) * q.z + sin(h) * q.w,
                            cos(h) * q.w - sin(h) * q.z,
                        )
                        m.twist.twist.linear.x += float(rng.normal(0, cfg["wheel_v_m_s"]))
                    writes.append((serialize_message(m), key))
                    count += 1
                conn.executemany("UPDATE messages SET data=? WHERE id=?", writes)
            if not count:
                raise ValueError(topic)
            counts[topic] = count
        conn.commit()
        if conn.execute("pragma quick_check").fetchone() != ("ok",):
            raise ValueError("Damaged noisy bag")
    (destination / "noise.json").write_text(json.dumps(dict(parameters=cfg, counts=counts), indent=2))


def greenhouse_noise(source, destination):
    """Perturb raw LiDAR once, then derive timed LIO clouds from those same returns."""
    import bisect, importlib.util, json, sqlite3
    import numpy as np
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2
    noisy_copy(source, destination)
    spec=importlib.util.spec_from_file_location('shared_cloud',ROOT/'src/legged_robot_urdf/scripts/benchmark_cloud.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    rng=np.random.default_rng([NOISE['seed'],0])
    db=next(destination.glob('*.db3'))
    with sqlite3.connect(db) as conn:
        raw_topic=conn.execute("SELECT id FROM topics WHERE name='/livox/points'").fetchone()[0]
        timed_topic=conn.execute("SELECT id FROM topics WHERE name='/benchmark/points'").fetchone()[0]
        raw_index={}
        cursor=conn.execute('SELECT id,data FROM messages WHERE topic_id=? ORDER BY id',(raw_topic,))
        while batch:=cursor.fetchmany(32):
            updates=[]
            for key,blob in batch:
                msg=deserialize_message(blob,PointCloud2)
                raw=np.ndarray((msg.height,msg.width),dtype=f'V{msg.point_step}',buffer=msg.data,
                               strides=(msg.row_step,msg.point_step)).ravel()
                fields={f.name:f.offset for f in msg.fields}
                dt=np.dtype(dict(names=['x','y','z'],formats=['<f4']*3,
                                 offsets=[fields[k] for k in ['x','y','z']],itemsize=msg.point_step))
                xyz=raw.view(dt)
                good=np.isfinite(np.c_[xyz['x'],xyz['y'],xyz['z']]).all(axis=1)
                keep=good & (rng.random(len(raw))>=NOISE['dropout'])
                packed=np.frombuffer(raw[keep].tobytes(),np.uint8).copy().reshape(-1,msg.point_step)
                values=np.ndarray((len(packed),3),'<f4',buffer=packed,
                                  offset=fields['x'],strides=(msg.point_step,4))
                radii=np.linalg.norm(values,axis=1)
                values*=1+(rng.normal(0,NOISE['range_m'],len(values))/np.maximum(radii,.1))[:,None]
                msg.height=1;msg.width=len(packed);msg.row_step=msg.width*msg.point_step
                msg.is_dense=True;msg.data=packed.tobytes()
                stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
                raw_index[stamp]=key;updates.append((serialize_message(msg),key))
            conn.executemany('UPDATE messages SET data=? WHERE id=?',updates)
        times=sorted(raw_index)
        def raw_at(stamp):
            j=bisect.bisect_left(times,stamp)
            candidate=min(times[max(0,j-1):j+1],key=lambda t:abs(t-stamp))
            if abs(candidate-stamp)>20000:raise ValueError('Missing synchronized raw LiDAR packet')
            blob=conn.execute('SELECT data FROM messages WHERE id=?',(raw_index[candidate],)).fetchone()[0]
            msg=deserialize_message(blob,PointCloud2)
            # Match the physical robot self filter used by the live frontend.
            dt=np.dtype(dict(names=['x','y','z'],formats=['<f4']*3,offsets=[0,4,8],itemsize=msg.point_step))
            raw=np.frombuffer(msg.data,dtype=f'V{msg.point_step}')
            xyz=raw.view(dt)
            x,y,z=xyz['x']+.72,xyz['y'],xyz['z']+.05
            keep=~((x>=-.78)&(x<=.77)&(abs(y)<=.5)&(z>=-.90)&(z<=.09))
            msg.data=raw[keep].tobytes();msg.width=int(keep.sum());msg.row_step=msg.width*msg.point_step
            return candidate,msg
        cursor=conn.execute('SELECT id,data FROM messages WHERE topic_id=? ORDER BY id',(timed_topic,))
        rebuilt=0
        while batch:=cursor.fetchmany(32):
            updates=[]
            for key,blob in batch:
                msg=deserialize_message(blob,PointCloud2)
                fields={f.name:f.offset for f in msg.fields}
                values=np.ndarray(msg.width,dtype=np.dtype(dict(names=['time'],formats=['<f4'],
                    offsets=[fields['time']],itemsize=msg.point_step)),buffer=msg.data)
                start=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
                end=start+int(round(float(values['time'].max())*1e9))
                t0,a=raw_at(start);t1,b=raw_at(end)
                first=module.BenchmarkCloud.unpack(a,0);second=module.BenchmarkCloud.unpack(b,1)
                if not len(first) or not len(second):raise ValueError('Empty simulated sweep half')
                second['time']=(t1-t0)*1e-9
                out=np.empty(len(first)+len(second),dtype=first.dtype)
                out[:len(first)]=first;out[len(first):]=second
                msg.width=len(out);msg.row_step=msg.width*msg.point_step;msg.data=out.tobytes()
                updates.append((serialize_message(msg),key));rebuilt+=1
            conn.executemany('UPDATE messages SET data=? WHERE id=?',updates)
    config=dict(NOISE,coherent_raw_and_timed_lidar=True,raw_packets=len(raw_index),rebuilt_sweeps=rebuilt,
                orientation_noise='none, ideal simulated IMU attitude retained')
    (destination/'coherence.json').write_text(json.dumps(config,indent=2))
