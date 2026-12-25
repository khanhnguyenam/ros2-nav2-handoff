"""GH02 paired evaluation. Primary endpoint is planar post-AMCL RMSE."""
from pathlib import Path
import csv
import hashlib
import json
import shutil
import sqlite3
import re

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from .metrics import trajectory, interpolate, global_estimates

from .paths import study_state, recorded_bag, RUN, OUT, ROBOT, METHODS, CASES, NATIVE, MAP, PROFILE, R, read, digest, save

def audit(bag):
    """Verify all receipt timestamps and serialized truth for the shared recording."""
    with sqlite3.connect(next(bag.glob('*.db3')).as_uri()+'?mode=ro',uri=True) as db:
        topics = {r[0] for r in db.execute("SELECT name FROM topics")}
        control = '/benchmark/control' if '/benchmark/control' in topics else '/cmd_vel_safe'
        if topics != {'/benchmark/imu','/benchmark/points','/benchmark/ground_truth','/livox/points',control}:
            raise ValueError(f'Unexpected sensor set {topics}')
        commands = db.execute('SELECT count(*) FROM messages JOIN topics ON topics.id=topic_id WHERE name=?',(control,)).fetchone()[0]
        if not commands:
            raise ValueError('Empty control stream')
        h = hashlib.sha256()
        for row in db.execute('SELECT id,topic_id,timestamp FROM messages ORDER BY id'):
            h.update(str(row).encode())
        truth = hashlib.sha256()
        for payload, in db.execute("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/benchmark/ground_truth') ORDER BY id"):
            truth.update(payload)
        count = db.execute("SELECT count(*) FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/benchmark/ground_truth')").fetchone()[0]
        return dict(control_samples=commands,timing=h.hexdigest(),truth=truth.hexdigest(),truth_count=count)


def load(folder, method, bag):
    meta = read(folder/'manifest.json')
    args = meta['args']
    if (meta['status']!='completed' or args['method']!=method or recorded_bag(args['dataset'])!=bag
        or args['rate']!=1 or args['clock_hz']!=100 or meta['map_sha256']!=digest(MAP)
        or meta['amcl_config_sha256']!=digest(PROFILE) or digest(folder/'amcl.yaml')!=digest(PROFILE)
        or digest(folder/'config'/f'{method}.yaml')!=digest(ROBOT/'config'/f'{method}.yaml')):
        raise ValueError(f'Incompatible run {folder}')
    rows = []
    grid = None
    with (folder/'measurements.jsonl').open() as stream:
        for line in stream:
            if not line.startswith(('{"kind": "truth"', '{"kind": "map"', '{"kind": "map_odom"', '{"kind": "estimate"')):
                continue
            r = json.loads(line)
            if r['kind']=='map':
                grid = np.asarray(r['data'],np.int16).reshape(r['height'],r['width'])
            else:
                rows.append(r)
    if grid is None:
        raise ValueError('Missing map')
    t,p,q = trajectory(rows,'truth')
    gt = (t,p+Rotation.from_quat(q).apply(R),q)
    glob = trajectory(global_estimates(rows),'global')
    delay = [r['arrival_sim']-r['stamp'] for r in rows if r['kind']=='estimate' and r['arrival_sim'] is not None]
    return gt,glob,grid,dict(run=folder.name,poses=len(glob[0]),max_gap_s=max(np.diff(glob[0])),
                             odom_delivery_p95_s=np.percentile(delay,95))


def resources(folder, method):
    """Sum simultaneous RSS first. Both scopes use identical sampling windows."""
    names = {int(pid): name for name, pid in re.findall(
        r"\[([\w.]+)-\d+\]: process started with pid \[(\d+)\]",
        (folder/'estimator.log').read_text())}
    native = {pid for pid, name in names.items() if name.startswith(NATIVE[method])}
    projection = 'livox_cloud_to_scan' if 'livox_cloud_to_scan' in names.values() else 'livox_cloud_to_scan.py'
    support = {'robot_state_publisher', projection}
    if 'component_container_isolated' in names.values():
        support.add('component_container_isolated')
    else:
        support.update(('map_server', 'amcl', 'lifecycle_manager'))
    if method != 'ekf':
        support.add('estimator_adapter')
    elif any(n.startswith(('kiss_icp','estimator_adapter','imu_covariance')) for n in names.values()):
        raise ValueError('EKF must run independently')
    system = native | {pid for pid, name in names.items() if name in support}
    if len(native) != (4 if method=='lio_sam' else 1) or support - set(names.values()):
        raise ValueError(f'Unexpected process set for {method}: {names}')
    groups = []
    with (folder/'resources.jsonl').open() as stream:
        for line in stream:
            r = json.loads(line)
            if r['pid'] not in system:
                continue
            if not groups or r['wall']-groups[-1][0] > .3:
                groups.append((r['wall'], {}))
            groups[-1][1][r['pid']] = (r['cpu_percent'], r['rss_bytes']/2**20)
    periods = [g for _,g in groups if system <= g.keys()]
    if len(periods) < 0.95*len(groups) or not periods:
        raise ValueError(f'Incomplete resource samples for {method}')
    def aggregate(pids):
        data = np.array([[g[p] for p in sorted(pids)] for g in periods]).sum(axis=1)
        return data[:,0].mean(), data[:,1].max()
    cpu, rss = aggregate(native)
    total, peak = aggregate(system)
    return dict(cpu_pct=cpu,peak_mib=rss,system_cpu_pct=total,system_peak_mib=peak,
                resource_samples=len(periods),algorithm_processes='|'.join(sorted(names[p] for p in native)),
                support_processes='|'.join(sorted(support)))


def rms(x):
    return np.sqrt(np.mean(x*x))


def body(xy,yaw):
    c,s = np.cos(yaw),np.sin(yaw)
    x,y = xy.T
    return np.c_[c*x+s*y,c*y-s*x]


def evaluate():
    OUT.mkdir(parents=True,exist_ok=True)
    states = {c:study_state(RUN/d/'state.json') for c,d in CASES.items()}
    gyro = Path(states['gyro']['runs']['capture'])
    hashes = audit(gyro/'bag')
    data, details = {}, {}
    grid = truth = None
    for case,state in states.items():
        if state.get('errors') or state['phase']!='replays_complete':
            raise ValueError(f'Incomplete {case} trial')
        for m in METHODS:
            folder = Path(state['runs'][m])
            gt,glob,loaded,info = load(folder,m,Path(state['runs']['capture'])/'bag')
            if grid is not None and not np.array_equal(grid,loaded):
                raise ValueError('Occupancy grids differ')
            grid = loaded
            data[case,m] = glob
            details[case,m] = dict(condition=case,method=m,**info,**resources(folder,m))
            if case=='gyro' and len(gt[0])==hashes['truth_count']:
                truth = gt
    # Use one full truth stream, shared by every estimator.
    if truth is None:
        raise ValueError("No lossless truth stream")
    t = np.arange(truth[0][0],truth[0][-1],.1)
    mask,p,r = interpolate(truth,t,.05)
    t,p,gy = t[mask],p[:,:2],r.as_euler('xyz')[:,2]
    valid = np.ones(len(t),bool)
    values = {}
    for key,tr in data.items():
        ok,x,q = interpolate(tr,t,.5)
        valid &= ok
        details[key]['coverage_pct'] = 100*ok.mean()
        a = np.full((len(t),3),np.nan)
        a[ok] = np.c_[x[:,:2],q.as_euler('xyz')[:,2]]
        values[key] = a
    if valid.sum()<10:
        raise ValueError('Insufficient overlap')
    t,p,gy = t[valid],p[valid],gy[valid]
    ticks = np.rint((t-t[0])*10).astype(int)
    _,i,j = np.intersect1d(ticks+10,ticks,return_indices=True)
    rel = body(p[j]-p[i],gy[i])
    route = np.loadtxt(gyro/'survey/route.csv',delimiter=',',skiprows=1)
    route_dist = cKDTree(route).query(p)[0]
    turn = (p[:,0]<3)|(p[:,0]>22.5)
    turn &= ~((p[:,1]<-8) & (p[:,0]<3))
    traces, scores, sections = {}, [], []
    for key,a in values.items():
        x,yaw = a[valid,:2],a[valid,2]
        d = (x-p)*100
        along,lat = body(d,gy).T
        e = np.linalg.norm(d,axis=1)
        angle = np.degrees(np.angle(np.exp(1j*(yaw-gy))))
        rpe = np.linalg.norm(body(x[j]-x[i],yaw[i])-rel,axis=1)*100
        row = dict(**details[key],samples=len(t),amcl_rmse_cm=rms(e),amcl_median_cm=np.median(e),
                   amcl_p95_cm=np.percentile(e,95),amcl_max_cm=e.max(),peak_time_s=t[e.argmax()],
                   end_cm=e[-1],yaw_rmse_deg=rms(angle),bias_x_cm=d[:,0].mean(),bias_y_cm=d[:,1].mean(),
                   lateral_rmse_cm=rms(lat),abs_lateral_p95_cm=np.percentile(abs(lat),95),
                   longitudinal_rmse_cm=rms(along),rpe_1s_cm=rms(rpe),pairs_1s=len(i),
                   over_10cm_pct=100*np.mean(e>10),over_25cm_pct=100*np.mean(e>25))
        scores.append(row)
        for label,sel in [('aisles',~turn),('headlands',turn)]:
            sections.append(dict(condition=key[0],method=key[1],section=label,samples=sel.sum(),
                                 rmse_cm=rms(e[sel]),p95_cm=np.percentile(e[sel],95),lateral_cm=rms(lat[sel])))
        traces[key] = np.c_[t,p,gy,x,yaw,e,lat,along,angle,turn]
    with (OUT/'traces.csv').open('w') as f:
        w = csv.writer(f)
        w.writerow('condition method time_s truth_x_m truth_y_m truth_yaw_rad map_x_m map_y_m map_yaw_rad error_cm lateral_cm longitudinal_cm yaw_error_deg headland'.split())
        for key,z in traces.items():
            w.writerows([*key,*v] for v in z)
    np.savetxt(OUT/'tracking.csv',np.c_[t,p,route_dist],delimiter=',',header='time_s,x_m,y_m,nearest_reference_sample_m',comments='')
    shutil.copy2(gyro/'survey/route.csv',OUT/'route.csv')
    save('scores.csv',scores)
    save('sections.csv',sections)
    study = dict(**hashes,capture_manifest=read(gyro/"manifest.json"),map_sha256=digest(MAP),amcl_sha256=digest(PROFILE),
                 capture=gyro.name,common_samples=len(t),common_pct=valid.mean()*100,start_s=t[0],end_s=t[-1],
                 distance_m=np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),route_rms_cm=100*rms(route_dist))
    (OUT/'study.json').write_text(json.dumps(study,indent=2))
    manifests = {r['run']: read(RUN/r['run']/'manifest.json') for r in scores}
    for name in ('navigation','short_navigation'):
        if (OUT/f'{name}.json').exists():
            run = read(OUT/f'{name}.json')['run']
            manifests[run] = read(RUN/run/'manifest.json')
    (OUT/'manifests.json').write_text(json.dumps(manifests,indent=2))
    if (OUT/'navigation.csv').exists():
        live=np.genfromtxt(OUT/'navigation.csv',names=True,delimiter=',')
        # Approximate map clearance using occupied cell centers and the known rigid footprint.
        yy,xx=np.nonzero(grid==100)
        pts=np.c_[(xx+.5)*.025-3.5,(yy+.5)*.025-9.5]
        tree=cKDTree(pts)
        gaps=[]
        for x,y,h in zip(live['truth_x'],live['truth_y'],live['truth_yaw']):
            center=[x+.3345*np.cos(h),y+.3345*np.sin(h)]
            nearby=pts[tree.query_ball_point(center,3.)]
            if not len(nearby):
                gaps.append([np.nan,np.nan]);continue
            delta=abs(body(nearby-center,np.full(len(nearby),h)))-[.775,.5]
            gaps.append([np.linalg.norm(np.maximum(delta-pad,0),axis=1).min()*100 for pad in [0,.06]])
        np.savetxt(OUT/'clearance.csv',np.c_[live['stamp_s'],gaps],delimiter=',',
                   header='stamp_s,nominal_gap_cm,padded_gap_cm',comments='')
