import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "results/lidar_imu_gyro/data"


def read(name):
    with (ROOT / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))


def verify_field():
    rows = read("scores")
    assert len(rows)==4 and {r["condition"] for r in rows} == {"gyro"}
    data = np.genfromtxt(ROOT/"traces.csv",delimiter=",",names=True,dtype=None,encoding="utf8")
    times = None
    keys = set()
    for row in rows:
        assert float(row["system_cpu_pct"]) >= float(row["cpu_pct"])
        assert float(row["system_peak_mib"]) >= float(row["peak_mib"])
        if row["method"] == "ekf":
            assert row["algorithm_processes"] == "ekf_node"
            assert "adapter" not in row["support_processes"]
        key = row["condition"],row["method"]
        assert key not in keys
        keys.add(key)
        a = data[(data["condition"]==key[0])&(data["method"]==key[1])]
        if times is None:
            times = a["time_s"]
        np.testing.assert_array_equal(times,a["time_s"])
        assert len(a)==int(row["samples"]) and np.all(np.diff(times)>0)
        e = 100*np.hypot(a["truth_x_m"]-a["map_x_m"],a["truth_y_m"]-a["map_y_m"])
        assert np.all(np.isfinite(e))
        np.testing.assert_allclose(e,a["error_cm"])
        np.testing.assert_allclose(e,np.hypot(a["lateral_cm"],a["longitudinal_cm"]))
        for k,v in dict(amcl_rmse_cm=np.sqrt(np.mean(e**2)),amcl_p95_cm=np.percentile(e,95),
                        amcl_max_cm=e.max(),end_cm=e[-1]).items():
            np.testing.assert_allclose(float(row[k]),v)
    for row in read("summary"):
        e = data["error_cm"][data["method"]==row["method"]]
        np.testing.assert_allclose(float(row["amcl_rmse_cm"]),np.sqrt(np.mean(e**2)))
    print("Verified all four gyro post-AMCL traces and scores.")


import argparse
import importlib.util
import unittest
from types import SimpleNamespace


class ImuWindowTest(unittest.TestCase):
    def test_gap_and_repeated_stamps(self):
        from sensor_msgs.msg import Imu

        path = Path(__file__).resolve().parents[1] / "src/legged_robot_urdf/scripts/benchmark_imu.py"
        spec = importlib.util.spec_from_file_location("benchmark_imu", path)
        imu = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(imu)
        published = []
        sensor = SimpleNamespace(
            last=None,
            window=[],
            gb=np.zeros(3),
            ab=np.zeros(3),
            rng=np.random.default_rng(7),
            get_parameter=lambda name: SimpleNamespace(value=0),
            pub=SimpleNamespace(publish=published.append),
        )
        for tick in [1, 2, 3, 5, 6, 6, *range(7, 25)]:
            msg = Imu()
            msg.header.stamp.nanosec = tick * 1000000
            msg.linear_acceleration.x = float(tick)
            msg.angular_velocity.z = (-1.0) ** tick
            imu.Sensor.receive(sensor, msg)
        self.assertEqual([m.header.stamp.nanosec for m in published], [14000000, 24000000])
        self.assertEqual([m.linear_acceleration.x for m in published], [9.5, 19.5])
        self.assertEqual([m.angular_velocity.z for m in published], [0.0, 0.0])


def packet(second, nanos):
    m = PointCloud2()
    m.header.stamp.sec = second
    m.header.stamp.nanosec = nanos
    m.header.frame_id = "lidar"
    points = np.array([[1.0, -1.0, 0.0], [1.0, 1.0, 0.0]], dtype="<f4")
    m.height = 1
    m.width = 2
    m.point_step = 12
    m.row_step = 24
    m.data = points.tobytes()
    m.fields = [
        PointField(name=k, offset=i * 4, datatype=7, count=1) for i, k in enumerate(("x", "y", "z"))
    ]
    return m


class CloudTests(unittest.TestCase):
    """Exercise installed C++ nodes on private topic names."""
    @classmethod
    def setUpClass(cls):
        import os
        import subprocess
        from ament_index_python.packages import get_package_prefix
        import rclpy
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import LaserScan
        global PointCloud2, PointField
        from sensor_msgs.msg import PointCloud2, PointField

        rclpy.init()
        cls.addClassCleanup(rclpy.shutdown)
        cls.node = rclpy.create_node('cpp_regression')
        cls.addClassCleanup(cls.node.destroy_node)
        prefix = '/cpp_test_' + str(os.getpid())
        folder = Path(get_package_prefix("legged_robot_urdf"))/"lib/legged_robot_urdf"
        for name, topics in [
            ('benchmark_cloud', ['/livox/points','/benchmark/points']),
            ('livox_cloud_to_scan', ['/livox/points','/livox/points_filtered','/scan','/imu/data','/tf','/tf_static']),
            ('ackermann_cmd_filter', ['/cmd_vel','/cmd_vel_safe']),
        ]:
            remaps = [v for t in topics for v in ('-r', t + ':=' + prefix + t)]
            child = subprocess.Popen([str(folder/name),'--ros-args',*remaps])
            cls.addClassCleanup(child.wait, 5)
            cls.addClassCleanup(child.terminate)
        cls.output, cls.scans, cls.cmds = [], [], []
        cls.cloud = cls.node.create_publisher(PointCloud2,prefix+'/livox/points',5)
        cls.control = cls.node.create_publisher(Twist,prefix+'/cmd_vel',5)
        subscriptions = [
            cls.node.create_subscription(PointCloud2,prefix+'/benchmark/points',cls.output.append,5),
            cls.node.create_subscription(LaserScan,prefix+'/scan',cls.scans.append,rclpy.qos.qos_profile_sensor_data),
            cls.node.create_subscription(Twist,prefix+'/cmd_vel_safe',cls.cmds.append,5),
        ]
        cls.spin_until(lambda: cls.cloud.get_subscription_count()==2 and
                       cls.control.get_subscription_count()==1 and
                       all(cls.node.count_publishers(s.topic_name) for s in subscriptions), 10)

    @classmethod
    def spin_until(cls, condition, timeout=2):
        import time
        import rclpy
        limit = time.monotonic()+timeout
        while not condition():
            if time.monotonic()>limit:
                raise AssertionError('Timed out waiting for C++ node')
            rclpy.spin_once(cls.node, timeout_sec=.02)

    def test_acquisition_times_and_padding(self):
        # Discovery may precede matching of the best-effort scan reader.
        # Prime it with an isolated stamp outside the sweep pairing window.
        timer = self.node.create_timer(.1, lambda: self.cloud.publish(packet(0,0)))
        try:
            self.spin_until(lambda: self.scans)
        finally:
            self.node.destroy_timer(timer)
        self.scans.clear()
        self.cloud.publish(packet(1,0))
        self.cloud.publish(packet(1,100000000))
        self.spin_until(lambda: self.output and len([s for s in self.scans if s.header.stamp.sec==1])>=2)
        m = self.output[-1]
        self.assertEqual(len(m.data), m.row_step * m.height)
        self.assertEqual(m.width, 2)
        self.assertEqual(m.header.stamp.sec, 1)
        dtype = np.dtype({"names":["time"],"formats":["<f4"],"offsets":[20],"itemsize":24})
        np.testing.assert_allclose(np.frombuffer(m.data,dtype=dtype)["time"], [0,.1],atol=1e-7)
        ranges = np.asarray(self.scans[-1].ranges)
        np.testing.assert_allclose(ranges[np.isfinite(ranges)], [np.sqrt(2)]*2)

    def test_time_reset_discards_pair(self):
        self.output.clear()
        for t in [2,1,1.1]:
            self.cloud.publish(packet(int(t),round((t-int(t))*1e9)))
        self.spin_until(lambda: self.output)
        self.assertEqual(len(self.output),1)
        self.assertEqual(self.output[0].header.stamp.sec,1)

    def test_filter_limits_reverse_and_watchdog(self):
        from geometry_msgs.msg import Twist
        def command(v,w):
            msg=Twist()
            msg.linear.x=v
            msg.angular.z=w
            self.cmds.clear()
            self.control.publish(msg)
            self.spin_until(lambda: self.cmds)
            return self.cmds[-1]
        self.assertEqual(command(float('nan'),1.).linear.x,0.)
        self.assertEqual(command(.01,1.).angular.z,0.)
        clipped=command(1.2,2.)
        self.assertAlmostEqual(clipped.linear.x,.8)
        self.assertAlmostEqual(clipped.angular.z,.8/1.51)
        self.assertEqual(command(-.3,0.).linear.x,0.)
        self.assertEqual(command(.2,0.).linear.x,.2)
        self.spin_until(lambda: len(self.cmds)>1)
        self.assertEqual(self.cmds[-1].linear.x,0.)


def row(kind, t, p, q=(0, 0, 0, 1)):
    return dict(kind=kind, stamp=t, p=list(p), q=list(q))


class EvaluationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        global evaluate, interpolate, Rotation
        from scipy.spatial.transform import Rotation

        from benchlib.metrics import evaluate, interpolate

    def test_fixed_frame_offset_does_not_count_as_drift(self):
        rows = []
        rotation = Rotation.from_euler("z", 0.4)
        for t in np.arange(1, 7, 0.02):
            p = np.array([t, 0.2 * t, 0.0])
            rows += [
                row("truth", t, p),
                row("estimate", t, rotation.inv().apply(p - [3, 2, 0]), rotation.inv().as_quat()),
            ]
        result = evaluate(rows, "estimate", 0.05)
        self.assertLess(result["ate_xyz_m"]["rmse"], 1e-10)
        self.assertLess(result["rpe"]["1.0s"]["translation_m"]["rmse"], 1e-10)

    def test_drift_is_detected(self):
        rows = []
        for t in np.arange(1, 7, 0.02):
            rows += [row("truth", t, [t, 0, 0]), row("estimate", t, [t, t * 0.1, 0])]
        self.assertGreater(evaluate(rows, "estimate", 0.05)["ate_xy_m"]["final"], 0.59)

    def test_large_truth_gap_rejected(self):
        truth = (np.array([1.0, 2.0, 3.0]), np.zeros((3, 3)), np.tile([0, 0, 0, 1], (3, 1)))
        mask, _, _ = interpolate(truth, np.array([1.5, 2.5]), 0.05)
        self.assertFalse(mask.any())

    def test_missing_method_is_explicit(self):
        self.assertEqual(evaluate([], "native", 0.05)["status"], "missing")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Check exported scores and run ROS unit tests")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--csv-only", action="store_true")
    modes.add_argument("--unit-only", action="store_true")
    modes.add_argument("--field", action="store_true")
    modes.add_argument("--amcl", action="store_true")
    args = parser.parse_args()
    if args.amcl or args.field:
        verify_field()
        raise SystemExit(0)
    if not args.unit_only:
        verify_field()

    if not args.csv_only:
        unittest.main(argv=["test.py"])
