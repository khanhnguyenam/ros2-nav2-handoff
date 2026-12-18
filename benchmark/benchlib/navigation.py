"""Run Nav2 trials sequentially. Use trial for one custom map or score for offline metrics."""

import argparse
if __package__:
    from .paths import RUN
else:
    from paths import RUN
import atexit
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import psutil
from scipy.spatial.transform import Rotation

if __package__:
    from .benchmark import HERE, METHODS, ROOT, Session, launch, save, stop, digest
    from .metrics import summary, trajectory, global_estimates, interpolate
    from .greenhouse import LANES
else:
    from benchmark import HERE, METHODS, ROOT, Session, launch, save, stop, digest
    from metrics import summary, trajectory, global_estimates, interpolate
    from greenhouse import LANES


def trial():
    p = argparse.ArgumentParser()
    p.add_argument("method", choices=["ekf", "kiss_icp", "fast_lio2", "lio_sam"])
    p.add_argument("--map", type=Path, default=ROOT / "src/legged_robot_urdf/maps/gh02_ground_truth.yaml")
    p.add_argument("--lio-config", type=Path)
    p.add_argument("--lio-output", choices=["imu", "mapping", "predicted"], default="imu")
    p.add_argument("--minimum-free-gb", type=float, default=2.0)
    p.add_argument(
        "--field",
        action="store_true",
        help="Use the current survey and attempt a complete seven-lane circuit",
    )
    a = p.parse_args()
    import rclpy
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from tf2_ros import Buffer, TransformListener

    session = Session(minimum_available_gb=a.minimum_free_gb)
    session.__enter__()
    atexit.register(session.__exit__, None, None, None)
    folder = RUN / ("nav-" + a.method + "-" + time.strftime("%Y%m%d-%H%M%S"))
    folder.mkdir(parents=True)
    save(ROOT, folder)
    config = []
    config_hash = None
    if a.lio_config:
        if a.method != "lio_sam":
            raise ValueError("--lio-config is for lio_sam only")
        path = folder / "lio_config.yaml"
        shutil.copy2(a.lio_config.resolve(), path)
        config_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        config = ["lio_config:=" + str(path.resolve())]
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(120 + os.getpid() % 100)
    env["ROS_LOCALHOST_ONLY"] = "1"
    env["GZ_PARTITION"] = "nav_" + folder.name
    env["ROS_LOG_DIR"] = str(folder / "ros_logs")
    os.environ.update(env)
    sim = launch(
        [
            "ros2",
            "launch",
            "legged_robot_urdf",
            "benchmark.launch.py",
            "nav:=True",
            "slam:=False",
            "gui:=False",
            "amcl_config:=" + str(ROOT / "src/legged_robot_urdf/config/gh02_amcl.yaml"),
            "estimator:=" + a.method,
            "lio_output:=" + a.lio_output,
            "map:=" + str(a.map.resolve()),
            "output_dir:=" + str(folder),
            *config,
        ],
        folder / "navigation.log",
        env,
    )
    result = []
    rclpy.init()
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    node = Node("navigation_trial")
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    state = node.create_client(GetState, "/bt_navigator/get_state")
    buffer = Buffer()
    _listener = TransformListener(buffer, node)
    try:
        ready = False
        deadline = time.monotonic() + 300
        while time.monotonic() < deadline:
            session.check_memory()
            if sim.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.2)
            if not state.service_is_ready():
                continue
            check = state.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, check, timeout_sec=2)
            if (
                check.done()
                and check.result()
                and check.result().current_state.id == 3
                and buffer.can_transform("map", "rear_axle", rclpy.time.Time())
                and client.server_is_ready()
                and node.get_clock().now().nanoseconds >= 6_000_000_000
            ):
                ready = True
                break
        if not ready:
            result.append({"status": "server_unavailable"})
        else:
            goals = [(3., -8.085, 0.), (4., -8.085, 0.)]
            if a.field:
                goals = []
                for i, y in enumerate(LANES):
                    heading = np.pi if i % 2 else 0.
                    if i:
                        goals.append((21.5 if i % 2 else 4., y, heading))
                    goals.append((3. if i % 2 else 22.5, y, heading))
            for x, y, heading in goals:
                print("Goal", x, y, heading, flush=True)
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = "map"
                goal.pose.pose.position.x = x
                goal.pose.pose.position.y = y
                goal.pose.pose.orientation.z = float(np.sin(heading / 2))
                goal.pose.pose.orientation.w = float(np.cos(heading / 2))
                feedback = []
                start_wall = time.monotonic()
                start_sim = node.get_clock().now().nanoseconds * 1e-9

                def callback(msg):
                    f = msg.feedback
                    feedback.append(
                        {
                            "sim_t": node.get_clock().now().nanoseconds * 1e-9,
                            "distance_remaining": f.distance_remaining,
                            "recoveries": f.number_of_recoveries,
                        }
                    )

                f = client.send_goal_async(goal, feedback_callback=callback)
                rclpy.spin_until_future_complete(node, f, timeout_sec=10)
                if not f.done() or not f.result() or not f.result().accepted:
                    result.append({"goal_x": x, "goal_y": y, "status": "rejected"})
                    if a.field:
                        break
                    continue
                h = f.result()
                future = h.get_result_async()
                deadline = time.monotonic() + (1800 if a.field else 200)
                while not future.done() and time.monotonic() < deadline:
                    session.check_memory()
                    if sim.poll() is not None:
                        break
                    rclpy.spin_once(node, timeout_sec=0.1)
                if future.done():
                    status = future.result().status
                else:
                    cancel = h.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5)
                    status = "timeout"
                result.append(
                    {
                        "goal_x": x,
                        "goal_y": y,
                        "heading": heading,
                        "status": status,
                        "start_sim": start_sim,
                        "end_sim": node.get_clock().now().nanoseconds * 1e-9,
                        "wall_duration": time.monotonic() - start_wall,
                        "feedback": feedback,
                    }
                )
                print("Status", status, flush=True)
                if a.field and status != 4:
                    break
    except KeyboardInterrupt:
        result.append({"status": "interrupted"})
    finally:
        (folder / "navigation_results.json").write_text(json.dumps(result, indent=2))
        stop(sim)
        node.destroy_node()
        rclpy.shutdown()
    (folder / "manifest.json").write_text(
        json.dumps(
            {
                "args": {
                    "method": a.method,
                    "map": str(a.map),
                    "lio_output": a.lio_output,
                    "lio_config_sha256": config_hash,
                },
                "protocol": "seven-lane survey, thirteen sequential Nav2 goals"
                if a.field
                else "common-map closed-loop, fixed controller, two short goals",
                "map_sha256": hashlib.sha256(a.map.with_suffix(".pgm").read_bytes()).hexdigest(),
                "amcl_sha256": hashlib.sha256((ROOT / "src/legged_robot_urdf/config/gh02_amcl.yaml").read_bytes()).hexdigest(),
            },
            indent=2,
        )
    )
    subprocess.run([sys.executable, HERE / "benchlib/metrics.py", "evaluate", str(folder)], check=True)
    subprocess.run(
        [
            sys.executable,
            __file__,
            "score",
            str(folder),

        ],
        check=True,
    )
    if result and all("start_sim" in g for g in result):
        navigation_export(folder)
    print("NAV RUN", folder)


def path_errors(point, vertices):
    if len(vertices) < 2:
        return None
    a, b = vertices[:-1], vertices[1:]
    v = b - a
    length = np.linalg.norm(v, axis=1)
    valid = length > 1e-6
    a, v, length = a[valid], v[valid], length[valid]
    if not len(a):
        return None
    u = np.sum((point - a) * v, axis=1) / (length * length)
    nearest = a + np.clip(u, 0, 1)[:, None] * v
    distance = np.linalg.norm(point - nearest, axis=1)
    i = np.argmin(distance)
    lateral = abs(v[i, 0] * (point[1] - a[i, 1]) - v[i, 1] * (point[0] - a[i, 0])) / length[i]
    return float(distance[i]), float(lateral)


def score():
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    p.add_argument("--world-to-map", nargs=3, type=float, default=[0., 0., 0.])
    a = p.parse_args()
    rows = [json.loads(s) for s in (a.run / "measurements.jsonl").read_text().splitlines()]
    t, pos, q = trajectory(rows, "truth")
    pos += Rotation.from_quat(q).apply([-.3395, 0., -.7969])
    xy = Rotation.from_euler("z", a.world_to_map[2]).apply(pos)[:, :2] + a.world_to_map[:2]
    plans = sorted(
        [
            r
            for r in rows
            if r["kind"] == "plan" and r.get("arrival_sim") is not None and len(r["points"]) > 1
        ],
        key=lambda r: r["arrival_sim"],
    )
    goals = json.loads((a.run / "navigation_results.json").read_text())
    report = {"world_to_map_fixed": a.world_to_map, "goals": []}
    for goal in goals:
        result = {k: v for k, v in goal.items() if k != "feedback"}
        if "start_sim" not in goal:
            report["goals"].append(result)
            continue
        valid = (t >= goal["start_sim"]) & (t <= goal["end_sim"])
        times = t[valid]
        points = xy[valid]
        if not len(points):
            result["truth_status"] = "missing"
            report["goals"].append(result)
            continue
        error = np.linalg.norm(points - [goal["goal_x"], goal.get("goal_y", 0.0)], axis=1)
        result["true_goal_error_m"] = summary(error)
        result["sim_duration_s"] = float(goal["end_sim"] - goal["start_sim"])
        result["time_to_goal_bands_s"] = {}
        for band in (0.5, 0.25, 0.1):
            inside = np.flatnonzero(error <= band)
            result["time_to_goal_bands_s"][str(band)] = (
                float(times[inside[0]] - goal["start_sim"]) if len(inside) else None
            )
        active_plans = [v for v in plans if goal["start_sim"] <= v["arrival_sim"] <= goal["end_sim"]]
        distances = []
        lateral = []
        plan_times = np.array([v["arrival_sim"] for v in active_plans])
        for j, point in zip(np.searchsorted(plan_times, times, side="right") - 1, points):
            if j < 0:
                continue
            e = path_errors(point, np.array(active_plans[j]["points"]))
            if e is not None:
                distances.append(e[0])
                lateral.append(e[1])
        if distances:
            result["truth_to_active_plan_m"] = summary(np.array(distances))
            result["truth_lateral_m"] = summary(np.array(lateral))
        report["goals"].append(result)
    (a.run / "navigation_metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


def navigation_export(run):
    """Reconstruct sensor-time localization and the latest plan during the live mission."""

    out = HERE / "results/data" if "seven-lane" in json.loads((run / "manifest.json").read_text()).get("protocol","") else run
    meta = json.loads((run / "manifest.json").read_text())
    if meta["amcl_sha256"] != digest(ROOT / "src/legged_robot_urdf/config/gh02_amcl.yaml") or meta["map_sha256"] != digest(
        ROOT / "src/legged_robot_urdf/maps/gh02_ground_truth.pgm"
    ):
        raise ValueError("Live test uses a different map or profile")
    result = json.loads((run / "navigation_metrics.json").read_text())
    raw = json.loads((run / "navigation_results.json").read_text())
    goals = result["goals"]
    with (run / "measurements.jsonl").open() as f:
        data = [
            json.loads(l)
            for l in f
            if l.startswith(
                ('{"kind": "truth"', '{"kind": "map_odom"', '{"kind": "estimate"', '{"kind": "plan"')
            )
        ]
    start = goals[0]["start_sim"]
    end = goals[-1]["end_sim"]
    t = np.arange(start, end, 0.1)
    ok, gt, rot = interpolate(trajectory(data, "truth"), t)
    gt += rot.apply([-.3395, 0., -.7969])
    t = t[ok]
    ok, pos, _ = interpolate(trajectory(global_estimates(data), "global"), t, 0.5)
    estimate = np.full((len(t), 2), np.nan)
    estimate[ok] = pos[:, :2]
    loc = np.linalg.norm(estimate - gt[:, :2], axis=1)
    dist = np.full(len(t), np.nan)
    ids = np.zeros(len(t))
    for i, g in enumerate(goals):
        g["recoveries"] = max((v["recoveries"] for v in raw[i]["feedback"]), default=0)
        plans = [
            v
            for v in data
            if v["kind"] == "plan"
            and v.get("arrival_sim") is not None
            and g["start_sim"] <= v["arrival_sim"] <= g["end_sim"]
            and len(v["points"]) >= 2
        ]
        plans.sort(key=lambda v: v["arrival_sim"])
        g["plan_count"] = len(plans)
        times = [v["arrival_sim"] for v in plans]
        for k in np.flatnonzero((t >= g["start_sim"]) & (t <= g["end_sim"])):
            ids[k] = i + 1
            j = np.searchsorted(times, t[k], side="right") - 1
            if j >= 0:
                e = path_errors(gt[k, :2], np.asarray(plans[j]["points"]))
                if e is not None:
                    dist[k] = e[0]
    log = (run / "navigation.log").read_text()
    result.update(
        run=run.name,
        method=meta["args"]["method"],
        duration_s=end - start,
        length_m=np.linalg.norm(np.diff(gt[:, :2], axis=0), axis=1).sum(),
        ticks=len(t),
        localization_ticks=int(ok.sum()),
        plan_ticks=int(np.isfinite(dist).sum()),
        localization_m=summary(loc[ok]) if ok.any() else None,
        plan_distance_m=summary(dist[np.isfinite(dist)]) if np.isfinite(dist).any() else None,
        lethal_start_warnings=log.count("Starting point in lethal space"),
        spin_failures=log.count("spin failed"),
    )
    np.savetxt(
        out / "navigation.csv",
        np.c_[t, ids, gt[:, :2], rot.as_euler("xyz")[:, 2], estimate, loc, dist],
        delimiter=",",
        header="stamp_s,goal_id,truth_x,truth_y,truth_yaw,amcl_x,amcl_y,localization_error_m,plan_distance_m",
        comments="",
    )
    (out / "navigation.json").write_text(json.dumps(result, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("methods", nargs="*", metavar="METHOD", help="Defaults to all four estimators")
    parser.add_argument("--minimum-free-gb", type=float, default=2.0)
    parser.add_argument("--lio-config", type=Path)
    parser.add_argument("--lio-output", choices=("imu", "mapping", "predicted"), default="imu")
    args = parser.parse_args()
    if set(args.methods) - set(METHODS):
        parser.error("Expected: " + ", ".join(METHODS))
    args.methods = args.methods or METHODS
    index_path = RUN / "serial-navigation.json"
    results = json.loads(index_path.read_text()) if index_path.exists() else {}
    for method in args.methods:
        # Recover from a killed previous launcher before starting the next one.
        with Session(minimum_available_gb=args.minimum_free_gb):
            pass
        stamp = time.strftime("%Y%m%d-%H%M%S")
        log = RUN / ("serial-" + method + "-" + stamp + ".log")
        print("START", method, flush=True)
        with log.open("w") as stream:
            command = [
                sys.executable,
                str(HERE / "benchlib/navigation.py"),
                "trial",
                method,
                "--minimum-free-gb",
                str(args.minimum_free_gb),
            ]
            if method == "lio_sam":
                command += ["--lio-output", args.lio_output]
                if args.lio_config:
                    command += ["--lio-config", str(args.lio_config.resolve())]
            process = subprocess.Popen(
                command, cwd=HERE.parent, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True
            )
            reason = None
            while process.poll() is None:
                available = psutil.virtual_memory().available / 1024**3
                if available < args.minimum_free_gb:
                    reason = f"RAM guard: {available:.2f} GiB available"
                    os.killpg(process.pid, signal.SIGKILL)
                    break
                time.sleep(0.25)
            process.wait()
        with Session(minimum_available_gb=0):
            pass
        if reason is None and process.returncode and "MemoryError" in log.read_text():
            reason = "RAM guard in navigation process"
        status = "ok" if process.returncode == 0 else "failed"
        results[method] = {
            "status": status,
            "exit_code": process.returncode,
            "reason": reason,
            "log": str(log),
        }
        index_path.write_text(json.dumps(results, indent=2) + "\n")
        print("FINISHED", method, status, reason or "", flush=True)
        if status != "ok":
            raise SystemExit(f"Navigation trial failed: {reason or log}")


if __name__ == "__main__":
    actions = {"trial": trial, "score": score}
    if len(sys.argv) > 1 and sys.argv[1] in actions:
        actions[sys.argv.pop(1)]()
    else:
        main()
