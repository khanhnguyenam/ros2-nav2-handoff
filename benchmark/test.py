import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "results/data"


def read(name):
    with (ROOT / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))


def verify_field():
    rows = read("scores")
    assert len(rows)==8
    data = np.genfromtxt(ROOT/"traces.csv",delimiter=",",names=True,dtype=None,encoding="utf8")
    times = None
    keys = set()
    for row in rows:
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
    print("Verified all eight post-AMCL traces and pooled scores.")


import argparse
import importlib.util
import unittest
from types import SimpleNamespace


def load_tests_modules():
    global PointCloud2, PointField, module
    from sensor_msgs.msg import PointCloud2, PointField

    path = Path(__file__).resolve().parents[1] / "src/legged_robot_urdf/scripts/benchmark_cloud.py"
    spec = importlib.util.spec_from_file_location("benchmark_cloud", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)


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
    setUpClass = staticmethod(load_tests_modules)

    def test_acquisition_times_and_padding(self):
        output = []
        fake = SimpleNamespace(
            previous=None,
            publisher=SimpleNamespace(publish=output.append),
            unpack=module.BenchmarkCloud.unpack,
        )
        module.BenchmarkCloud.receive(fake, packet(1, 0))
        module.BenchmarkCloud.receive(fake, packet(1, 100000000))
        self.assertEqual(len(output), 1)
        m = output[0]
        self.assertEqual(len(m.data), m.row_step * m.height)
        self.assertEqual(m.width, 2)
        self.assertEqual(m.header.stamp.sec, 1)
        dtype = np.dtype({"names": ["time"], "formats": ["<f4"], "offsets": [20], "itemsize": 24})
        values = np.frombuffer(m.data, dtype=dtype)["time"]
        np.testing.assert_allclose(values, [0, 0.1], atol=1e-7)

    def test_time_reset_discards_pair(self):
        output = []
        fake = SimpleNamespace(
            previous=None,
            publisher=SimpleNamespace(publish=output.append),
            unpack=module.BenchmarkCloud.unpack,
        )
        module.BenchmarkCloud.receive(fake, packet(2, 0))
        module.BenchmarkCloud.receive(fake, packet(1, 0))
        self.assertFalse(output)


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
