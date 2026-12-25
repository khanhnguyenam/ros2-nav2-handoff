"""Derive a shared IMU-noise replay from the original clean parallel drive."""
import json
import shutil
import numpy as np
import rosbag2_py as bag
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from benchlib.paths import RUN, study_state, read
from pathlib import Path

def main():
    source = Path(study_state(RUN/'parallel_validation/state.json')['runs']['capture'])
    target = RUN/'gyro_control'
    target.mkdir()
    out = target / 'bag'
    reader = bag.SequentialReader()
    writer = bag.SequentialWriter()
    opts = bag.ConverterOptions('', '')
    reader.open(bag.StorageOptions(uri=str(source/'bag'), storage_id='sqlite3'), opts)
    writer.open(bag.StorageOptions(uri=str(out), storage_id='sqlite3'), opts)
    topics = {'/benchmark/imu','/benchmark/points','/benchmark/ground_truth','/livox/points'}
    for t in reader.get_all_topics_and_types():
        if t.name in topics:
            writer.create_topic(t)
    reader.set_filter(bag.StorageFilter(topics=sorted(topics)))
    # Replay only logged control inputs, never survey pose or path error.
    controls = np.load(source/'survey/survey.npz')['track'][:, [0, 8, 9]]
    if not np.all(np.diff(controls[:, 0]) > 0):
        raise ValueError('Invalid control timestamps')
    writer.create_topic(bag.TopicMetadata(name='/benchmark/control',
                        type='geometry_msgs/msg/Twist', serialization_format='cdr'))
    i = 0
    rng = np.random.default_rng(7)
    sigma = .005
    errors = []
    while reader.has_next():
        name, data, stamp = reader.read_next()
        while i < len(controls) and round(controls[i, 0]*1e9) <= stamp:
            t, v, w = controls[i]
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(v), float(w)
            writer.write('/benchmark/control', serialize_message(cmd), round(t*1e9))
            i += 1
        if name == '/benchmark/imu':
            m = deserialize_message(data, Imu)
            if not np.allclose(np.diag(m.angular_velocity_covariance.reshape(3,3)),1e-6):
                raise ValueError('Expected clean simulated IMU')
            e = rng.normal(size=(4,3))[2]*sigma  # same draws as benchmark_imu
            errors.append(e)
            w = m.angular_velocity
            w.x, w.y, w.z = map(float, [w.x,w.y,w.z]+e)
            for axis in (0,4,8):
                m.angular_velocity_covariance[axis] = sigma**2
            data = serialize_message(m)
        writer.write(name,data,stamp)
    assert i == len(controls) and i > 0
    del writer
    (target/'survey').mkdir()
    shutil.copy2(source/'survey/route.csv',target/'survey/route.csv')
    meta = dict(status='completed',source=source.name,seed=7,gyro_std=sigma,
                controls=i,samples=len(errors),std_xyz=np.std(errors,axis=0).tolist())
    print(meta)
    (target/'manifest.json').write_text(json.dumps(meta,indent=2))
    (target/'state.json').write_text(json.dumps(dict(runs=dict(capture=str(target)),phase='capture')))

if __name__ == '__main__':
    main()
