"""Ground-truth-pose LiDAR reference survey for GH02. Run sequentially."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
REAR = 0.3395
LANES = [-8.085, -5.5, -2.75, 0., 2.75, 5.5, 8.085]


def route():
    """Independent full-site drive with two quarter turns per headland."""
    lanes = [LANES[k] for k in (0, 2, 5, 3, 1, 4, 6)]
    radius = 2.
    parts = []
    for i, y in enumerate(lanes):
        sign = (-1)**i
        start = 2. if i == 0 else (3. if sign == 1 else 22.5)
        end = 22.5 if sign == 1 else 3.
        x = np.linspace(start, end, int(abs(end-start)/.05)+1)
        parts.append(np.c_[x, np.full(len(x), y)])
        if i == len(lanes)-1:
            break
        dy = lanes[i+1]-y
        side = np.sign(dy)
        gap = abs(dy)-2*radius
        if gap < 0:
            raise ValueError("Lane spacing cannot fit both turns")
        a = np.linspace(0., math.pi/2, 64)
        first = np.c_[end+sign*radius*np.sin(a), y+side*radius*(1-np.cos(a))]
        second = np.c_[end+sign*radius*np.cos(a), lanes[i+1]-side*radius*(1-np.sin(a))]
        parts.extend([first[1:], np.linspace(first[-1], second[0], math.ceil(gap/.05)+1)[1:],
                      second[1:-1]])
    return np.vstack(parts)


def collect(dest):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Twist
    from sensor_msgs.msg import PointCloud2
    from rclpy.qos import qos_profile_sensor_data
    dest.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('gh02_reference_survey')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    poses, scans, points, track = [], [], [], []
    current = []
    def truth(m):
        p,q=m.pose.position,m.pose.orientation
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if current and stamp <= current[0]: return
        current[:] = [stamp,p.x,p.y,p.z,q.x,q.y,q.z,q.w]
        if not poses or stamp-poses[-1][0]>=.009: poses.append(current.copy())
    def cloud(m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if scans and stamp-scans[-1]<.249: return
        fields={f.name:f.offset for f in m.fields}
        if not all(k in fields for k in ('x','y','z')):return
        dt=np.dtype(dict(names=['x','y','z'],formats=['>f4' if m.is_bigendian else '<f4']*3,
                         offsets=[fields[k] for k in ['x','y','z']],itemsize=m.point_step))
        a=np.ndarray((m.height,m.width),dt,buffer=m.data,strides=(m.row_step,m.point_step))
        xyz=np.c_[a['x'].ravel(),a['y'].ravel(),a['z'].ravel()]
        d=np.hypot(xyz[:,0],xyz[:,1])
        good=np.isfinite(xyz).all(axis=1)&(xyz[:,2]>=-.8)&(xyz[:,2]<=.1)&(d>=.1)&(d<=12)
        xyz,d=xyz[good],d[good]
        if not len(xyz):return
        bins=np.floor((np.arctan2(xyz[:,1],xyz[:,0])+math.pi)/.005).astype(int)
        order=np.argsort(d,kind='stable')
        _,selected=np.unique(bins[order],return_index=True)
        points.append(xyz[order[selected]].astype(np.float32));scans.append(stamp)
    node.create_subscription(PoseStamped,'/benchmark/ground_truth',truth,10)
    node.create_subscription(PointCloud2,'/livox/points_filtered',cloud,qos_profile_sensor_data)
    path=route();np.savetxt(dest/'route.csv',path,delimiter=',',header='rear_x,rear_y',comments='')
    idx=0;start=None;last=-1;logged=-1;progress=None;finished=False;error_message=None
    last_checkpoint=time.monotonic()
    def save():
        offsets=np.r_[0,np.cumsum([len(p) for p in points])]
        np.savez_compressed(dest/'survey.npz',poses=np.asarray(poses),scan_t=np.asarray(scans),
                            offsets=offsets,points=np.concatenate(points) if points else np.empty((0,3)),
                            track=np.asarray(track),route=path)
    try:
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            if not current:continue
            t,x,y,z,qx,qy,qz,qw=current
            if start is None:start=t;progress=t
            if t-last<.04:continue
            last=t
            yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
            rear=np.array([x-REAR*math.cos(yaw),y-REAR*math.sin(yaw)])
            advance=int(np.argmin(np.sum((path[idx:idx+60]-rear)**2,axis=1)))
            if advance:idx+=advance;progress=t
            err=float(np.linalg.norm(path[idx]-rear))
            cmd=Twist()
            if t-start>=5 and not finished:
                if err>.45 or t-progress>25:raise RuntimeError(f'Route lost at {idx}, error {err:.3f}')
                if idx>=len(path)-4:
                    finished=True;done_at=t
                else:
                    dx,dy=path[min(idx+13,len(path)-1)]-rear
                    curvature=2*(dy*math.cos(yaw)-dx*math.sin(yaw))/(dx*dx+dy*dy)
                    cmd.linear.x=.19 if rear[0] < 4 or rear[0] > 21.5 else .30
                    cmd.angular.z=float(cmd.linear.x*np.clip(curvature,-1/1.51,1/1.51))
            pub.publish(cmd)
            if not track or t-track[-1][0]>=.099:
                track.append([t,x,y,yaw,rear[0],rear[1],idx,err,cmd.linear.x,cmd.angular.z])
            if int((t-start)//10)!=logged:
                logged=int((t-start)//10)
                print(f't={t-start:.1f}s route={idx}/{len(path)} base=({x:.2f},{y:.2f}) error={err:.3f}m scans={len(scans)}',flush=True)
            if time.monotonic()-last_checkpoint>90:
                save();last_checkpoint=time.monotonic()
            if finished and t-done_at>=3:break
            if t-start>900:raise TimeoutError('Survey exceeded 900 simulation seconds')
    except Exception as exc:
        error_message=repr(exc);raise
    finally:
        for _ in range(5):pub.publish(Twist());rclpy.spin_once(node,timeout_sec=.02)
        save()
        (dest/'capture.json').write_text(json.dumps(dict(finished=finished,error=error_message,
            scans=len(scans),pose_samples=len(poses),last_route_index=idx,route_points=len(path),
            duration_sim_s=(current[0]-start) if start else None),indent=2))
        node.destroy_node();rclpy.shutdown()
    print('FINISHED full GH02 reference survey',flush=True)


def build(dest):
    import cv2
    import yaml
    from scipy.spatial.transform import Rotation, Slerp
    import hashlib
    from PIL import Image
    capture=json.loads((dest/'capture.json').read_text())
    assert capture['finished'] and capture['error'] is None, 'Incomplete route'
    d=np.load(dest/'survey.npz')
    poses=d['poses'];st=d['scan_t'];points=d['points'];off=d['offsets']
    unique=np.r_[True,np.diff(poses[:,0])>0];poses=poses[unique]
    valid=(st>=poses[0,0])&(st<=poses[-1,0]);ts=st[valid]
    rotations=Slerp(poses[:,0],Rotation.from_quat(poses[:,4:8]))(ts)
    positions=np.column_stack([np.interp(ts,poses[:,0],poses[:,k]) for k in [1,2,3]])
    res=.025;origin=np.array([-3.5,-9.5]);shape=(760,1200)
    hits=np.zeros(shape,np.uint16);misses=np.zeros(shape,np.uint16)
    max_bracket=0.;used=0
    for j,k in enumerate(np.flatnonzero(valid)):
        right=np.searchsorted(poses[:,0],st[k],side='right')
        if 0<right<len(poses) and poses[right,0]-poses[right-1,0]>.05:continue
        if 0<right<len(poses):max_bracket=max(max_bracket,poses[right,0]-poses[right-1,0])
        r=rotations[j];base=positions[j]
        sensor=r.apply([.72,0,.05])+base
        xyz=r.apply(points[off[k]:off[k+1]]+[.72,0,.05])+base
        # GH02 terrain is near world Z=0. Select the vehicle collision-height
        # slice in the gravity frame, not in a tilted sensor frame.
        xyz=xyz[(xyz[:,2]>=.07)&(xyz[:,2]<=1.10)]
        ends=np.floor((xyz[:,:2]-origin)/res).astype(np.int32)
        start=np.floor((sensor[:2]-origin)/res).astype(np.int32)
        inside=(ends[:,0]>=0)&(ends[:,0]<shape[1])&(ends[:,1]>=0)&(ends[:,1]<shape[0])
        ends=ends[inside]
        mask=np.zeros(shape,np.uint8)
        cv2.polylines(mask,[np.array([start,e],np.int32) for e in ends],False,1,1)
        # Count evidence once per cell per scan, independent of beam density.
        if len(ends):
            ends=np.unique(ends,axis=0)
            mask[ends[:,1],ends[:,0]]=0
            hits[ends[:,1],ends[:,0]]+=1
        misses[mask!=0]+=1;used+=1
    occupied=(hits>=2)&(3*hits.astype(int)>misses)
    free=(misses>=2)&~occupied
    # The known driven body footprint supplies additional free-space evidence
    # where the forward-mounted sensor cannot see underneath the chassis.
    driven=np.zeros(shape,np.uint8)
    body=np.array([[-.76275,-.4424],[-.76275,.4424],[.61455,.4424],[.61455,-.4424]])
    for sample in d['track']:
        yaw=sample[3];c,sn=np.cos(yaw),np.sin(yaw)
        corners=body@np.array([[c,sn],[-sn,c]])+sample[1:3]
        cell=np.floor((corners-origin)/res).astype(np.int32)
        cv2.fillConvexPoly(driven,cell,1)
    driven_added=(driven!=0)&~occupied&~free
    free|=driven_added
    pixels=np.full(shape,205,np.uint8);pixels[free]=254;pixels[occupied]=0
    maps=ROOT/'src/legged_robot_urdf/maps';maps.mkdir(exist_ok=True)
    name='gh02_ground_truth'
    Image.fromarray(pixels[::-1]).save(maps/(name+'.pgm'))
    info=dict(image=name+'.pgm',mode='trinary',resolution=res,origin=[float(origin[0]),float(origin[1]),0.],
              negate=0,occupied_thresh=.65,free_thresh=.196)
    (maps/(name+'.yaml')).write_text(yaml.safe_dump(info,sort_keys=False))
    np.savetxt(dest/'ground_truth.tum', poses, fmt='%.9f')
    track=d['track'];err=track[:,7]
    np.savetxt(dest/'track.csv',track,delimiter=',',header='stamp_s,base_x,base_y,yaw,rear_x,rear_y,route_index,reference_distance_m,v,w',comments='')
    capture=json.loads((dest/'capture.json').read_text())
    assert capture['finished'] and capture['error'] is None,'Incomplete route, do not publish as final reference'
    summary=dict(kind='Ground-truth-pose LiDAR occupancy reference, not exact geometric truth',
        frame='Gazebo world XY, no trajectory fitting',world_height_band_m=[.07,1.10],resolution_m=res,origin=info['origin'],
        scans_total=len(st),scans_used=used,max_pose_interpolation_bracket_s=max_bracket,
        source_capture=dest.name,terrain='GH02 1900 mm rigid uneven soil',
        lidar_in_base_m=[.72,0,.05],lanes_y_m=LANES,occupied_cells=int(occupied.sum()),
        free_cells=int(free.sum()),driven_footprint_free_cells=int(driven_added.sum()),unknown_cells=int((~(free|occupied)).sum()),
        path_length_m=float(np.linalg.norm(np.diff(track[:,1:3],axis=0),axis=1).sum()),
        reference_distance_rms_m=float(np.sqrt(np.mean(err**2))),reference_distance_max_m=float(err.max()),
        map_sha256=hashlib.sha256((maps/(name+'.pgm')).read_bytes()).hexdigest(),
        evidence='Per scan, unique occupied and traversed cells. Occupied requires >=2 hits and 3*hits > misses. Free requires >=2 misses or a driven body footprint. Occupied cells are never cleared by footprint evidence.',
        notes='Only valid returns clear rays. Unknown cells are retained. Survey uses truth only for reference construction and capture control.')
    (maps/(name+'.json')).write_text(json.dumps(summary,indent=2))
    np.savez_compressed(dest/'evidence.npz',hits=hits,misses=misses,driven=driven)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f,a=plt.subplots(figsize=(12,8))
    a.imshow(pixels[::-1],cmap='gray',vmin=0,vmax=255,
             extent=[origin[0],origin[0]+shape[1]*res,origin[1],origin[1]+shape[0]*res])
    a.plot(d['route'][:,0],d['route'][:,1],'--',lw=.8,color='#d08028',label='Rear-axle reference')
    a.plot(track[:,1],track[:,2],lw=.9,color='#147e8a',label='Gazebo base trajectory')
    a.scatter(track[0,1],track[0,2],s=60,marker='o',color='#176847',label='Start')
    a.scatter(track[-1,1],track[-1,2],s=80,marker='*',color='#a63e27',label='Finish')
    a.set(xlabel='Gazebo world X (m)',ylabel='Gazebo world Y (m)',title='GH02 — Ground-truth-pose LiDAR reference map',aspect='equal')
    a.legend(loc='upper left',fontsize=9)
    f.tight_layout();f.savefig(ROOT/'benchmark/docs/gh02_reference.png',dpi=180)
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('action',choices=['collect','build'])
    p.add_argument('directory',type=Path);args=p.parse_args()
    (collect if args.action=='collect' else build)(args.directory.resolve())
