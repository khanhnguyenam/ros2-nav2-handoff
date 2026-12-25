"""Evaluate one recording, compare estimator runs."""

import argparse
import csv
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def trajectory(rows, kind):
    values = {r["stamp"]: r for r in rows if r["kind"] == kind and r.get("stamp", 0) > 0}
    values = [values[t] for t in sorted(values)]
    return (
        np.array([r["stamp"] for r in values]),
        np.array([r["p"] for r in values]).reshape(-1, 3),
        np.array([r["q"] for r in values]).reshape(-1, 4),
    )


def interpolate(traj, times, max_gap=0.05):
    t, p, q = traj
    if len(t) < 2:
        raise ValueError("At least two truth poses required")
    j = np.searchsorted(t, times, side="right").clip(1, len(t) - 1)
    mask = (times >= t[0]) & (times <= t[-1]) & ((t[j] - t[j - 1]) <= max_gap)
    selected = times[mask]
    positions = np.column_stack([np.interp(selected, t, p[:, k]) for k in range(3)])
    rotations = Slerp(t, Rotation.from_quat(q))(selected)
    return mask, positions, rotations


def summary(a):
    return {
        "rmse": float(np.sqrt(np.mean(a * a))),
        "median": float(np.median(a)),
        "p95": float(np.percentile(a, 95)),
        "max": float(np.max(a)),
        "final": float(a[-1]),
    }


def evaluate(rows, kind, max_gap, body_offset=None):
    truth = trajectory(rows, "truth")
    t, p, q = trajectory(rows, kind)
    if len(t) < 2:
        return {"status": "missing", "poses": len(t)}
    if body_offset is not None:
        p = p - Rotation.from_quat(q).apply(np.asarray(body_offset))
    mask, g, gr = interpolate(truth, t, max_gap)
    original = len(t)
    t, p, q = t[mask], p[mask], q[mask]
    if len(t) < 2:
        return {"status": "unpaired", "poses": original}
    r = Rotation.from_quat(q)
    align = gr[0] * r[0].inv()
    aligned = align.apply(p - p[0]) + g[0]
    ar = align * r
    e = np.linalg.norm(aligned - g, axis=1)
    xy = np.linalg.norm((aligned - g)[:, :2], axis=1)
    angle = (gr.inv() * ar).magnitude() * 180 / np.pi
    result = {
        "status": "ok",
        "poses": original,
        "paired": len(t),
        "paired_fraction": len(t) / original,
        "sim_duration_s": float(t[-1] - t[0]),
        "truth_duration_s": float(truth[0][-1] - truth[0][0]),
        "time_coverage_fraction": float((t[-1] - t[0]) / (truth[0][-1] - truth[0][0]))
        if truth[0][-1] > truth[0][0]
        else 0.0,
        "ate_xyz_m": summary(e),
        "ate_xy_m": summary(xy),
        "rotation_deg": summary(angle),
    }
    measurements = [row for row in rows if row["kind"] == kind]
    clouds = [row for row in rows if row["kind"] == "cloud"]
    ages = np.array(
        [row["arrival_sim"] - row["stamp"] for row in measurements if row.get("arrival_sim") is not None]
    )
    if len(ages):
        result["output_age_sim_s"] = summary(ages)
    if clouds and measurements and measurements[0].get("arrival_sim") is not None:
        result["first_output_after_first_cloud_s"] = float(
            measurements[0]["arrival_sim"] - clouds[0]["stamp"]
        )
    result["output_gaps_over_0_5s"] = int(np.sum(np.diff(t) > 0.5))
    result["rpe"] = {}
    for delta in (1.0, 5.0):
        i = np.arange(len(t))
        j = np.searchsorted(t, t + delta)
        valid = j < len(t)
        i, j = i[valid], j[valid]
        valid = np.abs(t[j] - t[i] - delta) < 0.05
        i, j = i[valid], j[valid]
        if not len(i):
            continue
        ep = r[i].inv().apply(p[j] - p[i])
        gp = gr[i].inv().apply(g[j] - g[i])
        er = r[i].inv() * r[j]
        gg = gr[i].inv() * gr[j]
        result["rpe"][str(delta) + "s"] = {
            "pairs": len(i),
            "translation_m": summary(np.linalg.norm(ep - gp, axis=1)),
            "rotation_deg": summary((gg.inv() * er).magnitude() * 180 / np.pi),
        }
    result["paired_data"] = np.column_stack([t, aligned, g, e, angle])
    return result


def global_estimates(rows):
    """Compose each output with the map correction available on delivery.

    SLAM TF may carry a future publication stamp. Use arrival ordering for
    causality, while retaining the estimator's acquisition stamp for truth.
    """
    correction = None
    output = []
    for row in sorted(rows, key=lambda r: r.get("arrival_wall", 0)):
        if row["kind"] == "map_odom":
            correction = row
        elif row["kind"] == "estimate" and correction is not None:
            rotation = Rotation.from_quat(correction["q"])
            pose = rotation.apply(row["p"]) + correction["p"]
            quat = (rotation * Rotation.from_quat(row["q"])).as_quat()
            output.append(dict(row, kind="global", frame="map", p=pose.tolist(), q=quat.tolist()))
    return output


def evaluate_run():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("--max-truth-gap", type=float, default=0.05)
    args = parser.parse_args()
    rows = []
    for line in (args.run / "measurements.jsonl").read_text().splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    rows += global_estimates(rows)
    report = {
        "alignment": "first paired SE3 pose, fixed scale=1",
        "max_truth_gap_s": args.max_truth_gap,
        "methods": {},
    }
    manifest = args.run / "manifest.json"
    method = (
        json.loads(manifest.read_text()).get("args", {}).get("method") if manifest.exists() else None
    )
    offsets = {"kiss_icp": [0, 0, 0], "fast_lio2": [0, 0, 0.05], "lio_sam": [0.72, 0.0, 0.05]}
    mapping_offset = offsets["lio_sam"]
    for kind in ("raw", "estimate", "native", "lio_mapping", "global"):
        try:
            measured = rows
            if kind in ('estimate', 'global', 'raw'):
                measured = []
                for row in rows:
                    if row['kind'] == 'truth':
                        pos = np.asarray(row['p']) + Rotation.from_quat(row['q']).apply([-.3395, 0., -.7969])
                        measured.append(dict(row, p=pos.tolist()))
                    else:
                        measured.append(row)
            if kind == "native" and method == "kiss_icp":
                ends = {
                    r["stamp"]: r["end_stamp"] for r in rows if r["kind"] == "cloud" and "end_stamp" in r
                }
                measured = [
                    dict(r, stamp=ends[r["stamp"]]) if r["kind"] == "native" else r
                    for r in rows
                    if r["kind"] != "native" or r["stamp"] in ends
                ]
            result = evaluate(
                measured,
                kind,
                args.max_truth_gap,
                offsets.get(method)
                if kind == "native"
                else (mapping_offset if kind == "lio_mapping" else None),
            )
            if kind in ("native", "lio_mapping"):
                result["body_offset_used"] = offsets.get(method) if kind == "native" else mapping_offset
        except ValueError as error:
            result = {"status": "invalid", "reason": str(error)}
        paired = result.pop("paired_data", None)
        if paired is not None:
            np.savetxt(
                args.run / (kind + "_errors.csv"),
                paired,
                delimiter=",",
                header="stamp,aligned_x,aligned_y,aligned_z,gt_x,gt_y,gt_z,error_m,rotation_deg",
                comments="",
            )
        report["methods"][kind] = result
    gt = trajectory(rows, "truth")
    report["ground_truth_poses"] = len(gt[0])
    (args.run / "metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


def compare():
    p = argparse.ArgumentParser()
    p.add_argument("runs", nargs="+", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--trajectory", choices=["estimate", "global"], default="estimate")
    p.add_argument("--end-time", type=float, default=float("inf"))
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    results = {}
    data = {}
    for run in a.runs:
        manifest = json.loads((run / "manifest.json").read_text())
        name = manifest["args"].get("method", run.name)
        if name in data or name in results:
            raise ValueError(f"Duplicate method: {name}")
        if manifest.get("status", "completed") != "completed":
            results[name] = {"status": "incomplete run"}
            continue
        rows = [json.loads(s) for s in (run / "measurements.jsonl").read_text().splitlines()]
        rows += global_estimates(rows)
        truth, estimate = trajectory(rows, "truth"), trajectory(rows, a.trajectory)
        if len(estimate[0]) < 2:
            results[name] = {"status": "failed", "poses": len(estimate[0])}
            continue
        data[name] = (truth, estimate)
    if data:
        start = max(max(g[0][0], e[0][0]) for g, e in data.values())
        end = min(min(g[0][-1], e[0][-1]) for g, e in data.values())
        times = np.arange(start, min(end, a.end_time), 0.1)
        paired = {}
        mask = np.ones(len(times), dtype=bool)
        for name, (g, e) in data.items():
            mg, gp, gr = interpolate(g, times, 0.05)
            me, ep, er = interpolate(e, times, 0.5)
            valid = mg & me
            mask &= valid
            paired[name] = (mg, gp, gr, me, ep, er)
        for name, (mg, gp, gr, me, ep, er) in paired.items():
            # Both interpolations are indexed by their own validity masks.
            gp, gr = gp[mask[mg]], gr[mask[mg]]
            ep, er = ep[mask[me]], er[mask[me]]
            if len(gp) < 2:
                results[name] = {"status": "insufficient common overlap"}
                continue
            align = gr[0] * er[0].inv()
            aligned = align.apply(ep - ep[0]) + gp[0]
            pos = np.linalg.norm((aligned - gp)[:, :2], axis=1)
            ang = (gr.inv() * align * er).magnitude() * 180 / np.pi
            results[name] = {
                "status": "ok",
                "common_samples": len(pos),
                "common_start": float(times[mask][0]),
                "common_end": float(times[mask][-1]),
                "ate_xy_m": summary(pos),
                "rotation_deg": summary(ang),
            }
            result = results[name]
            result["rpe"] = {}
            # Match discrete ticks to avoid 1.0 s rounding up to 1.1 s.
            ticks = np.flatnonzero(mask)
            for delta in (1.0, 5.0):
                target = ticks + round(delta * 10)
                jj = np.searchsorted(ticks, target)
                ii = np.flatnonzero(jj < len(ticks))
                jj = jj[ii]
                valid = ticks[jj] == target[ii]
                ii, jj = ii[valid], jj[valid]
                if len(ii):
                    pe = er[ii].inv().apply(ep[jj] - ep[ii])
                    pg = gr[ii].inv().apply(gp[jj] - gp[ii])
                    re = er[ii].inv() * er[jj]
                    rg = gr[ii].inv() * gr[jj]
                    if delta == 1.0:
                        np.savetxt(
                            a.output / (name + "_rpe.csv"),
                            np.c_[
                                times[mask][ii],
                                times[mask][jj],
                                np.linalg.norm(pe - pg, axis=1),
                                (rg.inv() * re).magnitude() * 180 / np.pi,
                            ],
                            delimiter=",",
                            header="start_s,end_s,translation_m,rotation_deg",
                            comments="",
                        )
                    result["rpe"][str(delta) + "s"] = {
                        "pairs": len(ii),
                        "translation_m": summary(np.linalg.norm(pe - pg, axis=1)),
                        "rotation_deg": summary((rg.inv() * re).magnitude() * 180 / np.pi),
                    }
            np.savetxt(
                a.output / (name + ".csv"),
                np.column_stack([times[mask], aligned, gp, pos, ang]),
                delimiter=",",
                header="stamp,x,y,z,gt_x,gt_y,gt_z,error_m,rotation_deg",
                comments="",
            )
        import os

        os.environ.setdefault("MPLCONFIGDIR", "/tmp/ackermann-mpl")
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7), layout="constrained")
        for name, result in results.items():
            if result.get("status") != "ok":
                continue
            values = np.loadtxt(a.output / (name + ".csv"), delimiter=",", skiprows=1)
            ax1.plot(values[:, 0] - values[0, 0], values[:, 7] * 100, label=name)
            ax2.plot(values[:, 1], values[:, 2], label=name)
        if mask.any():
            ax2.plot(gp[:, 0], gp[:, 1], "k--", label="Gazebo truth")
        ax1.set(
            xlabel="Simulation time (s)",
            ylabel="XY error (cm)",
            title="Initial-pose alignment; common timestamp grid",
        )
        ax2.set(xlabel="World X (m)", ylabel="World Y (m)")
        ax2.set_aspect("equal", adjustable="datalim")
        for ax in (ax1, ax2):
            ax.grid(alpha=0.3)
            ax.legend()
        fig.savefig(a.output / "comparison.png", dpi=170)
        plt.close(fig)
    (a.output / "comparison.json").write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2))


def available_errors(run, truth, times, *, allow_late=False):
    estimates = []
    with (run / "measurements.jsonl").open() as stream:
        for line in stream:
            r = json.loads(line)
            if r["kind"] == "estimate" and r.get("arrival_sim") is not None:
                estimates.append(r)
    estimates.sort(key=lambda r: r["arrival_wall"])
    stamp = np.array([r["stamp"] for r in estimates])
    arrival = np.maximum.accumulate(np.maximum(stamp, [r["arrival_sim"] for r in estimates]))
    p = np.array([r["p"] for r in estimates])
    q = Rotation.from_quat([r["q"] for r in estimates])
    paired, gp, gr = interpolate(truth, stamp)
    i = np.flatnonzero(paired)[0]
    if not allow_late and stamp[i] >= times[0]:
        raise ValueError(f"Initialization overlaps motion in {run}")
    aligned = (gr[0] * q[i].inv()).apply(p - p[i]) + gp[0]
    j = np.searchsorted(arrival, times, side="right") - 1
    valid, target, _ = interpolate(truth, times)
    error = np.full(len(times), np.nan)
    error[valid] = np.linalg.norm((aligned[j[valid]] - target)[:, :2], axis=1)
    error[(j < i) | (times - stamp[j] > 0.25)] = np.nan
    return error


def resources(folder, start, end):
    stamps = []
    for line in (folder / "measurements.jsonl").read_text().splitlines():
        row = json.loads(line)
        if row["kind"] == "truth" and row.get("arrival_sim") is not None:
            stamps.append((row["arrival_wall"], row["arrival_sim"]))
    wall, sim = np.array(sorted(stamps)).T
    groups = []
    last = -1
    for line in (folder / "resources.jsonl").read_text().splitlines():
        r = json.loads(line)
        if r["wall"] - last > 0.5:
            groups.append([np.interp(r["wall"], wall, sim), 0.0, 0.0])
        last = r["wall"]
        if r["name"].startswith(("lio_sam_", "ekf_node", "kiss_icp_node", "fastlio_mapping")):
            groups[-1][1] += r["cpu_percent"]
            groups[-1][2] += r["rss_bytes"] / 2**20
    active = np.array([g for g in groups if start <= g[0] < end and g[2]])
    if len(active) < 5:
        raise ValueError(f"Insufficient process samples in {folder}")
    np.savetxt(folder / "cost.csv", active, delimiter=",", header="sim_s,cpu_pct,rss_mib", comments="")
    return np.mean(active[:, 1]), np.max(active[:, 2])


def measure(folder):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu

    rows = [
        json.loads(line) for line in (folder / "baseline/measurements.jsonl").read_text().splitlines()
    ]
    start = min(r["arrival_sim"] for r in rows if r["kind"] == "command" and abs(r["v"]) > 0.01)
    t, p, q = trajectory(rows, "truth")
    valid = (t >= start) & (t < start + 13)
    angles = Rotation.from_quat(q[valid]).as_euler("xyz", degrees=True)
    db = next((folder / "bag").glob("*.db3"))
    imu = []
    with sqlite3.connect(f"file:{db}?mode=ro", uri=True) as conn:
        for (data,) in conn.execute(
            "SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/benchmark/imu') ORDER BY timestamp"
        ):
            m = deserialize_message(data, Imu)
            ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if start <= ts < start + 13:
                imu.append([ts, m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y])
    imu = np.array(imu)
    if np.ptp(imu[:, 0]) < 12.8 or np.ptp(t[valid]) < 12.8:
        raise ValueError(f"Incomplete maneuver recording in {folder}")
    return dict(
        run=folder.name,
        z_span_mm=1000 * np.ptp(p[valid, 2]),
        z_std_mm=1000 * np.std(p[valid, 2]),
        roll_std_deg=np.std(angles[:, 0]),
        pitch_std_deg=np.std(angles[:, 1]),
        max_abs_tilt_deg=np.max(np.abs(angles[:, :2])),
        vertical_accel_std_mps2=np.std(imu[:, 1]),
        roll_pitch_rate_rms_dps=np.rad2deg(np.sqrt(np.mean(np.sum(imu[:, 2:] ** 2, axis=1)))),
        x_span_m=np.ptp(p[valid, 0]),
    )


def help_metrics():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=["evaluate", "compare"])
    p.parse_args()


if __name__ == "__main__":
    actions = {"evaluate": evaluate_run, "compare": compare}
    if len(sys.argv) > 1 and sys.argv[1] in actions:
        actions[sys.argv.pop(1)]()
    else:
        help_metrics()
