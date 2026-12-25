"""Rebuild the paper figures from synchronized GH02 post-AMCL tables."""
import csv
import zipfile
from tempfile import TemporaryDirectory
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

from .paths import RESULTS, OUT, FIG, METHODS, read

CASES = {"gyro": "Gyro noise"}
COLORS = ["#0069a8", "#cd5900", "#008561", "#99418f"]
STYLES = ["-", (0, (5, 2)), (0, (3, 1, 1, 1)), (0, (1, 1))]
INK = "#162e42"
NAMES = list(METHODS.values())
def formatted(x, column):
    return f"{x:.3f}" if column == 2 else f"{x:.2f}"


def load():
    study = read(OUT / "study.json")
    with (OUT / "scores.csv").open() as stream:
        scores = {(r["condition"], r["method"]): r for r in csv.DictReader(stream)}
    if set(scores) != {("gyro", m) for m in METHODS}:
        raise ValueError("Expected four gyro runs. Rebuild CSVs with run.py --evaluate.")
    traces = {key: [] for key in scores}
    with (OUT / "traces.csv").open() as stream:
        for r in csv.DictReader(stream):
            traces[r["condition"], r["method"]].append([
                float(r[k]) for k in ("time_s", "truth_x_m", "truth_y_m", "truth_yaw_rad",
                                       "map_x_m", "map_y_m", "map_yaw_rad", "yaw_error_deg")])
    summary = []
    for method in METHODS:
        errors, headings = [], []
        for case in CASES:
            key = case, method
            z = np.asarray(traces[key])
            if len(z) != study["common_samples"] or not np.isfinite(z).all():
                raise ValueError(f"Invalid samples for {key}")
            if key == ("gyro", "ekf"):
                reference = z[:, :4]
            np.testing.assert_allclose(z[:, :4], reference, atol=1e-9, rtol=0)
            yaw = np.degrees(np.angle(np.exp(1j * (z[:, 6] - z[:, 3]))))
            np.testing.assert_allclose(yaw, z[:, 7], atol=1e-9)
            e = 100 * np.linalg.norm(z[:, 4:6] - z[:, 1:3], axis=1)
            np.testing.assert_allclose(np.mean(e**2)**.5, float(scores[key]["amcl_rmse_cm"]))
            errors.extend(e)
            headings.extend(yaw)
            traces[key] = z
        summary.append([np.mean(np.square(errors))**.5, np.percentile(errors, 95),
                        np.mean(np.square(headings))**.5,
                        np.mean([float(scores[c, method]["cpu_pct"]) for c in CASES]),
                        max(float(scores[c, method]["peak_mib"]) for c in CASES)])
    return traces, scores, np.asarray(summary), study


def legend(fig, truth=False):
    handles = [Line2D([], [], color=c, ls=s, lw=1.6, label=n)
               for c, s, n in zip(COLORS, STYLES, NAMES)]
    if truth:
        handles.insert(0, Line2D([], [], color="black", lw=1.8, label="Ground truth"))
    fig.legend(handles=handles, loc="upper center", ncol=len(handles), frameon=False,
               handlelength=2.8, columnspacing=1.6, bbox_to_anchor=(.5, .995))


def bars(scores):
    fig, axes = plt.subplots(3, 2, figsize=(8.2, 7.1))
    fig.subplots_adjust(left=.14, right=.98, top=.91, bottom=.06, hspace=.55, wspace=.52)
    fig.suptitle("GH02  /  Post-AMCL errors   ·   Lower is better", weight="bold")
    metrics = [("amcl_rmse_cm", "XY RMSE (cm)"), ("amcl_p95_cm", "XY P95 (cm)"),
               ("lateral_rmse_cm", "Lateral RMSE (cm)"), ("longitudinal_rmse_cm", "Longitudinal RMSE (cm)"),
               ("yaw_rmse_deg", "Yaw RMSE (deg)"), ("amcl_max_cm", "Maximum XY error (cm)")]
    for ax, (key, label) in zip(axes.flat, metrics):
        values = [float(scores["gyro", m][key]) for m in METHODS]
        bars = ax.barh(NAMES, values, .6, color=COLORS)
        labels = ax.bar_label(bars, fmt="%.3f", padding=3, fontsize=8)
        labels[np.argmin(values)].set_weight("bold")
        ax.invert_yaxis()
        ax.set_xlim(0, max(values)*1.30)
        ax.grid(axis="x")
        ax.set_title(label, loc="left")
    return fig


@matplotlib.rc_context({"text.color":"black"})
def contrasts(scores):
    keys = ["amcl_rmse_cm", "amcl_p95_cm", "lateral_rmse_cm", "longitudinal_rmse_cm",
            "yaw_rmse_deg", "amcl_max_cm", "cpu_pct", "peak_mib"]
    labels = ["XY RMSE", "XY P95", "Lateral RMSE", "Longitudinal RMSE",
              "Yaw RMSE", "Maximum XY error", "Mean CPU", "Peak RSS"]
    values = np.array([[float(scores["gyro", m][k]) for k in keys] for m in METHODS])
    idx = list(METHODS).index("fast_lio2")
    others = [i for i in range(len(values)) if i != idx]
    change = 100*(values[others]-values[idx])/values[others]
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    fig.subplots_adjust(left=.035, right=.965, top=.84, bottom=.14)
    rows = [[label] + [f"{v:+.2f}%" for v in row] for label, row in zip(labels, change.T)]
    paper_table(ax, ["Metric"] + [NAMES[i] for i in others], rows, [.34,.22,.22,.22])
    fig.suptitle("FAST-LIO2 relative to each comparator", weight="bold", y=.97)
    fig.text(.5,.89,"Positive values indicate lower error or cost for FAST-LIO2.", ha="center")
    fig.text(.5,.05,"Relative difference (%) = 100 × (comparator − FAST-LIO2) / comparator", ha="center", fontsize=8)
    return fig


def paper_table(ax, labels, rows, widths, minima=None):
    ax.axis("off")
    tab = ax.table(cellText=rows, colLabels=labels, colWidths=widths,
                   cellLoc="center", bbox=[0,0,1,1])
    tab.auto_set_font_size(False)
    tab.set_fontsize(9)
    for (i,j), cell in tab.get_celld().items():
        cell.set_linewidth(0)
        cell.set_facecolor("white")
        best = minima is not None and i and j and minima[i-1,j-1]
        cell.set_text_props(color="black", weight="bold" if not i or best else "normal",
                            ha="center" if j else "left")
    for y in (0, len(rows)/(len(rows)+1), 1):
        ax.plot([0,1], [y,y], transform=ax.transAxes, color="black",
                lw=.55 if 0 < y < 1 else .9, clip_on=False, zorder=5)


@matplotlib.rc_context({"text.color":"black"})
def table(values):
    fig, ax = plt.subplots(figsize=(7.2, 2.45))
    fig.subplots_adjust(left=.02, right=.98, bottom=.26, top=.96)
    labels = ["Estimator", "XY RMSE\n(cm)", "XY P95\n(cm)", "Yaw RMSE\n(deg)",
              "Mean CPU\n(% core)", "Peak RSS\n(MiB)"]
    cells = [[n]+[formatted(x,j) for j,x in enumerate(row)] for n, row in zip(NAMES, values)]
    paper_table(ax, labels, cells, [.19,.15,.14,.18,.18,.16], values == values.min(axis=0))
    fig.text(.025,.135,"Gyro noise SD = 0.005 rad/s per axis. Bold indicates the minimum in each column.",fontsize=8)
    fig.text(.025,.05,"Algorithm only. One core equals 100%. RSS is the sampled peak.",fontsize=8)
    return fig


def route(traces, case):
    fig, axes = plt.subplots(1,2,figsize=(7.2,3.55),gridspec_kw={"width_ratios":[1.45,1]})
    fig.subplots_adjust(left=.073,right=.97,top=.79,bottom=.16,wspace=.32)
    legend(fig, True)
    x,y = traces[case,"ekf"][:,1:3].T
    for ax in axes:
        ax.plot(x,y,color="black",lw=1.8)
        for i,m in enumerate(METHODS):
            z = traces[case,m]
            ax.plot(z[:,4],z[:,5],color=COLORS[i],ls=STYLES[i],lw=.85)
        ax.set_aspect("equal",adjustable="box")
        ax.set_xlabel("World X (m)")
        ax.set_ylabel("World Y (m)")
        ax.grid()
    left,right=axes
    left.set(xlim=(0,25),ylim=(-9,9),yticks=[-8,-4,0,4,8])
    left.set_title("(a) Full route · "+CASES[case])
    left.add_patch(Rectangle((21.5,-8.5),3.5,6.25,fill=False,ec="#555555",ls="--",lw=.8))
    right.set(xlim=(21.5,25),ylim=(-8.5,-2.25),xticks=[22,23,24,25],yticks=[-8,-6,-4,-3])
    right.set_title("(b) First turn")
    return fig


def history(traces):
    fig, axes = plt.subplots(3,1,squeeze=False,figsize=(7.2,6.0),sharex=True,sharey="row")
    fig.subplots_adjust(left=.115,right=.98,top=.875,bottom=.09,wspace=.1,hspace=.16)
    legend(fig)
    for col,(case,title) in enumerate(CASES.items()):
        axes[0,col].set_title(title)
        for i,m in enumerate(METHODS):
            z=traces[case,m]
            t=z[:,0]-z[0,0]
            gaps=np.where(np.diff(t)>.15)[0]+1
            residuals=[100*(z[:,4]-z[:,1]),100*(z[:,5]-z[:,2]),z[:,7]]
            for ax,e in zip(axes[:,col],residuals):
                ax.plot(np.insert(t,gaps,np.nan),np.insert(e,gaps,np.nan),color=COLORS[i],
                        ls=STYLES[i],lw=.65,alpha=.92)
        for ax in axes[:,col]:
            ax.grid()
            ax.axhline(0,color="#677785",lw=.55,zorder=1)
            ax.set_xlim(0,t[-1])
        axes[-1,col].set_xlabel("Elapsed time (s)")
    for row,label in enumerate(["X error (cm)", "Y error (cm)", "Yaw error (deg)"]):
        axes[row,0].set_ylabel(label)
    return fig


def regions():
    with (OUT/"sections.csv").open() as f:
        rows = {(r["section"], r["method"]):r for r in csv.DictReader(f)}
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.35), sharey=True)
    fig.subplots_adjust(left=.15, right=.98, bottom=.24, top=.79)
    for ax, area in zip(axes, ["aisles", "headlands"]):
        values = [float(rows[area,m]["rmse_cm"]) for m in METHODS]
        ax.bar_label(ax.barh(NAMES,values,.58,color=COLORS),fmt="%.2f",padding=3)
        ax.set_title(area.title())
        ax.grid(axis="x")
        ax.set_xlabel("XY RMSE (cm)")
        ax.set_xlim(0,max(values)*1.24)
    axes[0].invert_yaxis()
    fig.suptitle("Parallel steering   /   Post-AMCL position error",weight="bold")
    fig.text(.5,.04,"Headlands use ground-truth x < 3 m or x > 22.5 m. Panels use separate scales.",ha="center",fontsize=8)
    return fig


@matplotlib.rc_context({"text.color":"black"})
def compute_table(scores):
    fig, ax = plt.subplots(figsize=(7.2, 3.3))
    fig.subplots_adjust(left=.03, right=.97, bottom=.27, top=.84)
    labels = ["Estimator", "Algorithm\nCPU (%)", "Algorithm\nRSS (MiB)", "System\nCPU (%)", "System\nRSS (MiB)"]
    keys = ("cpu_pct","peak_mib","system_cpu_pct","system_peak_mib")
    data = np.array([[float(scores["gyro", m][k]) for k in keys] for m in METHODS])
    rows = [[name]+[f"{v:.2f}" for v in values] for name,values in zip(NAMES,data)]
    paper_table(ax, labels, rows, [.22,.19,.2,.19,.2], data == data.min(axis=0))
    fig.suptitle("Compute cost by measurement scope", weight="bold")
    fig.text(.035,.18,"System includes the estimator, applicable adapter, scan projection, AMCL, map server,",fontsize=8)
    fig.text(.035,.12,"robot state publisher and lifecycle manager. Inputs are prerecorded. Nav2 control is excluded.",fontsize=8)
    fig.text(.035,.06,"Mean CPU relative to one core. Peak summed RSS can count shared memory more than once.",fontsize=8)
    return fig


def render(bundle=False):
    traces,scores,values,study=load()
    fields = ["method","amcl_rmse_cm","amcl_p95_cm","amcl_max_cm","lateral_rmse_cm","yaw_rmse_deg","cpu_pct","peak_mib","system_cpu_pct","system_peak_mib"]
    with (OUT/"summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["method","amcl_rmse_cm","amcl_p95_cm","max_cm","lateral_cm","yaw_deg","cpu_pct","peak_mib","system_cpu_pct","system_peak_mib"])
        writer.writerows([scores["gyro", m][k] for k in fields] for m in METHODS)
    plt.rcParams.update({"font.size":9,"axes.titlesize":10,"axes.titleweight":"bold",
        "axes.spines.top":False,"axes.spines.right":False,"axes.axisbelow":True,
        "axes.edgecolor":"#81919e","axes.linewidth":.6,"grid.color":"#dae1e6",
        "grid.linewidth":.5,"text.color":INK,"axes.labelcolor":INK,"axes.titlecolor":INK,
        "pdf.fonttype":42,"path.simplify":False,"hatch.linewidth":.5})
    jobs={"errors":lambda:bars(scores),"tables":lambda:table(values), "compute":lambda:compute_table(scores),
          "route_gyro":lambda:route(traces,"gyro"),"comparison":lambda:contrasts(scores),
          "sections":regions,"history":lambda:history(traces)}
    with TemporaryDirectory(dir=RESULTS) as tmp:
        stage=Path(tmp)
        with PdfPages(stage/"report.pdf") as pdf:
            for name,make in jobs.items():
                fig=make()
                pdf.savefig(fig)
                fig.savefig(stage/(name+".pdf"))
                fig.savefig(stage/(name+".png"),dpi=450)
                plt.close(fig)
        lines=["# GH02 parallel steering — route study", "",
               f"Four estimators shared {study['common_samples']:,} matched timestamps over {study['distance_m']:.2f} m. The new recording visits lanes 1, 3, 6, 4, 2, 5 and 7 on the same map. Parallel steering was used with shared Gaussian gyro noise (0.005 rad/s per axis at 100 Hz, seed 7).  These are paired measurements from one simulated route.", "",
               "1. Horizontal bars compare six error metrics after AMCL against Gazebo rear-axle truth.",
               "2. The comparison uses each peer as the percentage denominator. The main comparison reports algorithm-only CPU and peak RSS. The compute table adds localization support processes, including AMCL, scan projection, map server, TF adapter where applicable, robot state publisher and lifecycle manager. Both scopes use simultaneous samples at about 1 Hz. RSS can double-count shared pages. Playback, recording, simulator, offline sensor preparation and vehicle control are excluded.",
               "3. Each trajectory plot overlays four estimates and ground truth in the world frame. The dashed box marks the first turn shown at right. Overlapping lines reflect the scale of the greenhouse.",
               "4. Signed errors are estimates minus truth in world coordinates. Yaw differences wrap to ±180°. Gaps indicate missing paired samples.", "",
               "These replays use a known start and ideal simulated IMU orientation. They do not establish closed-loop navigation performance."]
        lines.extend(["", "No wheel inputs. Standalone EKF uses logged forward commands for prediction and gyro yaw rate for correction. Command samples reflect the survey controller and are not measured velocities. Native KISS-ICP uses LiDAR only. FAST-LIO2 and LIO-SAM consume LiDAR and IMU. The route was previously used for parameter selection. Noise is simulated and uncalibrated.", "", "Ground truth drove the reference survey. Headlands are defined by rear-axle x below 3 m or above 22.5 m. This drive shares the original greenhouse map."])
        (stage/"manuscript.md").write_text("\n".join(lines)+"\n")
        tex=[r"\begin{tabular}{lrrrrr}",r"\hline",r"Estimator & XY RMSE & XY P95 & Yaw RMSE & CPU & Peak RSS \\",
             r" & cm & cm & deg & \% core & MiB \\",r"\hline"]
        for n,row in zip(NAMES,values):
            cells=[r"\textbf{%s}"%formatted(v,j) if v==low else formatted(v,j) for j,(v,low) in enumerate(zip(row,values.min(axis=0)))]
            tex.append(" & ".join([n,*cells])+r" \\")
        (stage/"table.tex").write_text("\n".join(tex+[r"\hline",r"\end{tabular}"])+"\n")
        compute = [r"\begin{tabular}{lrrrr}", r"\hline",
                   r"Estimator & \multicolumn{2}{c}{Algorithm} & \multicolumn{2}{c}{Localization system} \\",
                   r" & CPU (\%) & RSS (MiB) & CPU (\%) & RSS (MiB) \\", r"\hline"]
        for name, method in zip(NAMES, METHODS):
            fields = ("cpu_pct","peak_mib","system_cpu_pct","system_peak_mib")
            numbers = [f"{float(scores['gyro',method][k]):.2f}" for k in fields]
            compute.append(" & ".join([name,*numbers])+r" \\")
        (stage/"compute.tex").write_text("\n".join(compute+[r"\hline",r"\end{tabular}"])+"\n")
        FIG.mkdir(exist_ok=True)
        for f in stage.iterdir():
            f.replace((RESULTS if f.name in {"report.pdf","table.tex","compute.tex","manuscript.md"} else FIG)/f.name)
    for suffix in ("png", "pdf"):
        (FIG / f"route_noisy.{suffix}").unlink(missing_ok=True)
    if bundle:
        with zipfile.ZipFile(RESULTS/"gh02_bundle.zip","w",zipfile.ZIP_DEFLATED) as archive:
            for f in sorted(RESULTS.rglob("*")):
                if f.is_file() and (f.parent == FIG or f.name in {"report.pdf", "table.tex", "compute.tex", "manuscript.md", "study.json", "steering.json", "first_pass.csv", "tuning.csv", "scores.csv", "summary.csv", "sections.csv", "traces.csv", "route.csv", "tracking.csv", "manifests.json"}):
                    archive.write(f,f.relative_to(RESULTS))
