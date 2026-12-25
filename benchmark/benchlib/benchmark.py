"""Collect a GH02 survey or replay one estimator."""

import argparse
if __package__:
    from .paths import RUN
else:
    from paths import RUN
import atexit
import csv
import fcntl
import hashlib
import json
import os
import platform
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import psutil

ROOT = Path(__file__).resolve().parents[2]
TOPICS = [
    "/benchmark/imu",
    "/benchmark/points",
    "/benchmark/ground_truth",
    "/livox/points",
]


LOCK = RUN / ".experiment.lock"


class Session:
    def __init__(self, minimum_available_gb=2.0):
        self.minimum_available = int(minimum_available_gb * 1024**3)

    def __enter__(self):
        LOCK.parent.mkdir(exist_ok=True)
        self.stream = LOCK.open("w")
        try:
            fcntl.flock(self.stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.stream.close()
            raise RuntimeError("Another benchmark trial is active; experiments must run one at a time")
        self.cleanup_orphans()
        self.check_memory()
        return self

    def __exit__(self, *_):
        self.cleanup_orphans()
        fcntl.flock(self.stream, fcntl.LOCK_UN)
        self.stream.close()

    def processes(self):
        own = os.getpid()
        for process in psutil.process_iter(["pid"]):
            if process.pid == own:
                continue
            try:
                partition = process.environ().get("GZ_PARTITION", "")
                if partition.startswith(("ackermann_benchmark_", "nav_nav-")):
                    yield process
            except (psutil.Error, PermissionError, OSError):
                pass

    def cleanup_orphans(self):
        remaining = list(self.processes())
        if not remaining:
            return
        for process in remaining:
            try:
                process.send_signal(signal.SIGINT)
            except psutil.Error:
                pass
        remaining = self._wait(remaining, 8)
        for process in remaining:
            try:
                process.terminate()
            except psutil.Error:
                pass
        remaining = self._wait(remaining, 4)
        for process in remaining:
            try:
                process.kill()
            except psutil.Error:
                pass
        self._wait(remaining, 2)
        if list(self.processes()):
            raise RuntimeError("Previous benchmark processes are still alive")

    @staticmethod
    def _wait(processes, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            alive = []
            for p in processes:
                try:
                    if p.is_running() and p.status() != psutil.STATUS_ZOMBIE:
                        alive.append(p)
                except psutil.Error:
                    pass
            if not alive:
                return []
            processes = alive
            time.sleep(0.1)
        return processes

    def check_memory(self):
        available = psutil.virtual_memory().available
        if available < self.minimum_available:
            raise MemoryError(f"Only {available / 1024**3:.2f} GiB available; trial stopped before OOM")

    def wait(self, process, timeout, poll=0.5):
        deadline = time.monotonic() + timeout
        while process.poll() is None:
            self.check_memory()
            if time.monotonic() > deadline:
                raise TimeoutError("Trial exceeded wall-time limit")
            time.sleep(poll)
        return process.returncode


def save(root, folder):
    sources = {}
    for pattern in (
        "src/legged_robot_urdf/**/*.py",
        "src/legged_robot_urdf/**/*.cpp",
        "src/legged_robot_urdf/**/*.hpp",
        "src/legged_robot_urdf/**/*.yaml",
        "src/legged_robot_urdf/**/*.urdf",
        "src/legged_robot_urdf/**/*.sdf",
        "src/legged_robot_urdf/maps/*.pgm",
        "benchmark/**/*.py",
    ):
        for p in root.glob(pattern):
            sources[str(p.relative_to(root))] = hashlib.sha256(p.read_bytes()).hexdigest()
    import re

    urdf = (root / "src/legged_robot_urdf/urdf/legged_robot.urdf").read_text()
    for mesh in set(re.findall(r"package://legged_robot_urdf/([^\"]+)", urdf)):
        p = root / "src/legged_robot_urdf" / mesh
        if p.is_file():
            sources[str(p.relative_to(root))] = hashlib.sha256(p.read_bytes()).hexdigest()
    info = {
        "platform": platform.platform(),
        "machine": platform.machine(),
        "robot_files_sha256": sources,
    }
    (folder / "provenance.json").write_text(json.dumps(info, indent=2))
    shutil.copytree(root / "src/legged_robot_urdf/config", folder / "config", dirs_exist_ok=True)
    diff = subprocess.run(
        ["git", "diff", "--", "src/legged_robot_urdf"], cwd=root, capture_output=True, text=True
    )
    (folder / "robot_changes.patch").write_text(diff.stdout)


def launch(args, log, env):
    file = open(log, "w")
    return subprocess.Popen(args, stdout=file, stderr=subprocess.STDOUT, start_new_session=True, env=env)


def stop(process):
    if process.poll() is not None:
        return
    # ros2 launch forwards SIGINT to its children; signaling the entire group
    # here would deliver it twice and interrupt recorder cleanup.
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def monitor(processes, path, done):
    with open(path, "w", buffering=1) as stream:
        known = {}
        while not done.wait(1.0):
            candidates = []
            for proc in processes:
                try:
                    candidates.extend(
                        [psutil.Process(proc.pid), *psutil.Process(proc.pid).children(recursive=True)]
                    )
                except psutil.Error:
                    pass
            for proc in candidates:
                try:
                    proc = known.setdefault(proc.pid, proc)
                    stream.write(
                        json.dumps(
                            dict(
                                wall=time.monotonic(),
                                pid=proc.pid,
                                name=proc.name(),
                                cpu_percent=proc.cpu_percent(),
                                rss_bytes=proc.memory_info().rss,
                            )
                        )
                        + "\n"
                    )
                except psutil.Error:
                    pass


def trial():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="action", required=True)
    c = sub.add_parser("collect")
    c.add_argument("name")
    c.add_argument("--greenhouse", action="store_true", default=True)
    r = sub.add_parser("replay")
    r.add_argument("dataset", type=Path)
    r.add_argument("method", choices=["ekf", "kiss_icp", "fast_lio2", "lio_sam"])
    r.add_argument("--rate", type=float, default=1.0)
    r.add_argument("--clock-hz", type=float, default=100.0)
    r.add_argument("--play-delay", type=float, default=0.0)
    r.add_argument("--field-survey", action="store_true")
    r.add_argument("--reference-map", type=Path)
    r.add_argument("--amcl-config", type=Path)
    r.add_argument("--mapping", action="store_true")
    r.add_argument("--lio-config", type=Path)
    r.add_argument("--lio-output", choices=["imu", "mapping", "predicted"], default="imu")
    a = p.parse_args()
    session = Session(minimum_available_gb=1.5 if a.action == "replay" else 1.0)
    session.__enter__()
    atexit.register(session.__exit__, None, None, None)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(120 + os.getpid() % 100)
    env["ROS_LOCALHOST_ONLY"] = "1"
    env["GZ_PARTITION"] = "ackermann_benchmark_" + stamp
    folder = (
        RUN / ((a.name if a.action == "collect" else a.method) + "-" + stamp)
    )
    folder.mkdir(parents=True, exist_ok=False)
    save(ROOT, folder)
    env["ROS_LOG_DIR"] = str(folder / "ros_logs")
    metadata = {
        "status": "running",
        "action": a.action,
        "args": vars(a),
        "domain": env["ROS_DOMAIN_ID"],
        "lock": json.loads((ROOT / "benchmark/sources.lock.json").read_text()),
    }
    if a.action == "replay" and a.lio_config:
        if a.method != "lio_sam":
            raise ValueError("--lio-config is for lio_sam only")
        source = a.lio_config.resolve()
        destination = folder / "lio_config.yaml"
        shutil.copy2(source, destination)
        metadata["lio_config_sha256"] = hashlib.sha256(destination.read_bytes()).hexdigest()
    (folder / "manifest.json").write_text(json.dumps(metadata, indent=2, default=str))
    if a.action == "replay" and a.amcl_config:
        source = a.amcl_config.resolve()
        destination = folder / "amcl_config.yaml"
        shutil.copy2(source, destination)
        metadata["amcl_config_sha256"] = hashlib.sha256(destination.read_bytes()).hexdigest()
        a.amcl_config = destination
        (folder / "manifest.json").write_text(json.dumps(metadata, indent=2, default=str))
    processes = []
    done = threading.Event()
    thread = threading.Thread(
        target=monitor, args=(processes, folder / "resources.jsonl", done), daemon=True
    )
    thread.start()
    completed = False
    try:
        if a.action == "collect":
            sim = launch(
                [
                    "ros2",
                    "launch",
                    "legged_robot_urdf",
                    "benchmark.launch.py",
                    "gui:=False",
                    "nav:=False",
                    "x:=2.3395", "y:=-8.085",
                ],
                folder / "simulation.log",
                env,
            )
            processes.append(sim)
            bag = launch(
                ["ros2", "bag", "record", "--use-sim-time", "-o", str(folder / "bag"), *TOPICS, "/cmd_vel_safe"],
                folder / "record.log",
                env,
            )
            processes.append(bag)
            # Driver waits for /clock; initial stationary segment initializes all filters.
            drive = launch(
                [sys.executable, str(ROOT / "benchmark/benchlib/greenhouse.py"), "collect", str(folder / "survey")],
                folder / "drive.log",
                env,
            )
            processes.append(drive)
            code = session.wait(drive, timeout=7200)
            if code:
                raise RuntimeError("Drive failed; see drive.log")
        else:
            if not (a.dataset / "metadata.yaml").exists():
                raise ValueError("dataset must name a rosbag directory")
            options = ["lio_output:=" + a.lio_output]
            if a.amcl_config:
                if not a.reference_map:
                    raise ValueError("--amcl-config requires --reference-map")
                dest = folder / "amcl.yaml"
                shutil.copy2(a.amcl_config, dest)
                metadata["amcl_sha256"] = digest(dest)
                options.append("amcl_config:=" + str(dest))
            if a.field_survey:
                options.append("field_survey:=True")
            if a.reference_map:
                if a.mapping:
                    raise ValueError("Choose either mapping or localization")
                options.append("reference_map:=" + str(a.reference_map.resolve()))
                metadata["map_sha256"] = hashlib.sha256(
                    a.reference_map.with_suffix(".pgm").read_bytes()
                ).hexdigest()
            if a.lio_config:
                options += ["lio_config:=" + str((folder / "lio_config.yaml").resolve())]
            est = launch(
                [
                    "ros2",
                    "launch",
                    "legged_robot_urdf",
                    "benchmark.launch.py",
                    "simulation:=False",
                    "ekf_control:=/benchmark/control",
                    "nav:=False",
                    "estimator:=" + a.method,
                    "mapping:=" + str(a.mapping),
                    "output_dir:=" + str(folder),
                    *options,
                ],
                folder / "estimator.log",
                env,
            )
            processes.append(est)
            if a.reference_map:
                for _ in range(120):
                    if "Managed nodes are active" in (folder / "estimator.log").read_text():
                        break
                    time.sleep(0.25)
                else:
                    raise RuntimeError("Map server or AMCL failed to activate")
            time.sleep(4)
            bag_info = (a.dataset / 'metadata.yaml').read_text()
            control = '/benchmark/control' if '/benchmark/control' in bag_info else '/cmd_vel_safe'
            if control not in bag_info:
                raise ValueError('Missing control input for standalone EKF study')
            play = launch(
                [
                    "ros2",
                    "bag",
                    "play",
                    str(a.dataset),
                    *(["--delay", str(a.play_delay)] if a.play_delay else []),
                    "--clock", str(a.clock_hz),
                    "--rate",
                    str(a.rate),
                    "--topics",
                    *TOPICS, control,
                    *(["--remap", "/cmd_vel_safe:=/benchmark/control"] if control == "/cmd_vel_safe" else []),
                ],
                folder / "play.log",
                env,
            )
            processes.append(play)
            session.wait(play, timeout=1000)
            if play.returncode:
                raise RuntimeError("Bag playback failed")
            time.sleep(3)
        for process in reversed(processes):
            stop(process)
        completed = True
    finally:
        for process in reversed(processes):
            stop(process)
        done.set()
        thread.join(timeout=3)
        metadata["status"] = "completed" if completed else "failed_or_interrupted"
        (folder / "manifest.json").write_text(json.dumps(metadata, indent=2, default=str))
    measured = folder / "baseline" if a.action == "collect" else folder
    if (measured / "measurements.jsonl").exists():
        subprocess.run(
            [sys.executable, str(ROOT / "benchmark/benchlib/metrics.py"), "evaluate", str(measured)], check=True
        )
    if a.action == "replay":
        metrics = json.loads((measured / "metrics.json").read_text())
        if metrics["methods"]["estimate"]["status"] != "ok":
            raise RuntimeError("Playback completed but estimator produced no usable trajectory")
    print("RUN", folder)


HERE = Path(__file__).resolve().parents[1]

METHODS = ("ekf", "kiss_icp", "fast_lio2", "lio_sam")


def digest(path):
    hasher = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024**2), b""):
            hasher.update(block)
    return hasher.hexdigest()


if __name__ == "__main__":
    trial()
