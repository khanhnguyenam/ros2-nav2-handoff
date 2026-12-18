# GH02 benchmark

[Report](results/report.pdf) · [Findings](results/manuscript.md) · [Scores](results/data/scores.csv) · [Figures](results/figures/) · [Survey](docs/gh02_reference.md) · [Design](docs/evaluation_design.md) · [References](docs/REFERENCES.md)

## Offline report

Run from the repository root with NumPy, Matplotlib and Pillow. Keep the exported CSV and JSON files in `results/data` and the frozen GH02 map and configuration in the ROS package. Plotting does not require a ROS installation, SciPy, rosbags or a running simulator.

```bash
python3 benchmark/test.py --csv-only
python3 benchmark/report.py
python3 benchmark/report.py --bundle
```

Plots go to `results/figures`. The PDF, Markdown, LaTeX table and optional ignored ZIP go to `results`. The ZIP includes manifests and analysis tables. It excludes raw recordings.

## Data collection and evaluation

Build the ROS workspace and upstream dependencies first. The default dataset directory is `~/robot-datasets/gh02`. Set ROBOT_DATA_ROOT to its parent to change locations. Each study reuses completed trials in that dataset tree. Use a separate empty data root for independent captures or after sensor, vehicle or algorithm changes.

```bash
source benchmark/env.sh
export ROBOT_DATA_ROOT="$HOME/robot-datasets"
python3 benchmark/run.py
python3 benchmark/run.py --noise
python3 benchmark/run.py --evaluate
python3 benchmark/report.py --bundle
python3 benchmark/test.py
```

The first command after export records or reuses a seven-lane capture and replays four estimators sequentially. The second uses its noisy copy. Add `--method fast_lio2` to limit either replay command to a single method. Evaluation requires both complete studies. It verifies shared ground truth, receipt timestamps, occupancy grid and profiles before exporting post-AMCL metrics. The primary metric pools the two conditions with equal weight. They represent one drive with one seeded perturbation.

## Separate Nav2 check

```bash
python3 benchmark/benchlib/navigation.py trial fast_lio2 --field
```

The full mission attempts thirteen goals and stops at the first unsuccessful action. Omitting `--field` runs the short two-goal check. The published long trial is an interrupted diagnostic. Its limited coverage is documented in the report. Do not interpret replay results as proof of live mission completion.
