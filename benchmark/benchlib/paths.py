from pathlib import Path
import csv, hashlib, json
HERE = Path(__file__).resolve().parents[1]
import os
RUN = Path(os.environ.get("ROBOT_DATA_ROOT", Path.home() / "robot-datasets")).expanduser().absolute() / "gh02"
RESULTS = HERE / 'results'
OUT = RESULTS / 'data'
FIG = RESULTS / 'figures'
ROBOT = HERE.parent / 'src/legged_robot_urdf'
METHODS = {'ekf':'Wheel + IMU EKF', 'kiss_icp':'KISS-ICP', 'fast_lio2':'FAST-LIO2', 'lio_sam':'LIO-SAM'}
COLORS = ['#315b88','#b36512','#008778','#974b70']
CASES = {'clean':'gh02_study','noisy':'gh02_noise'}
NATIVE = dict(ekf='ekf_node',kiss_icp='kiss_icp_node',fast_lio2='fastlio_mapping',lio_sam='lio_sam_')
MAP = ROBOT/'maps/gh02_ground_truth.pgm'
PROFILE = ROBOT/'config/gh02_amcl.yaml'
R = [-.3395,0,-.7969]


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(name, rows):
    with (OUT/name).open('w', newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)




def study_state(path):
    """Keep recorded provenance intact when the dataset root moves."""
    state = read(path)
    state['runs'] = {label: str(RUN / Path(p).name) for label, p in state['runs'].items()}
    if 'source' in state:
        state['source'] = str(RUN / Path(state['source']).name)
    return state


def recorded_bag(path):
    p = Path(path)
    return RUN / p.parent.name / p.name
