"""Build pinned external estimators or record their source revisions."""

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXT = ROOT / "external"
LOCK = json.loads((ROOT / "benchmark/sources.lock.json").read_text())


def run(args, **kwargs):
    print("+", " ".join(map(str, args)), flush=True)
    subprocess.run(list(map(str, args)), check=True, **kwargs)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fetch-only", action="store_true")
    parser.add_argument(
        "--lock", action="store_true", help="Record revisions and local patches instead of building"
    )
    a = parser.parse_args()
    if a.lock:
        return lock_sources()
    (EXT / "src").mkdir(parents=True, exist_ok=True)
    (EXT / "COLCON_IGNORE").touch()
    for name, item in LOCK.items():
        path = EXT / "src" / name
        if not path.exists():
            run(["git", "init", path])
            run(["git", "-C", path, "remote", "add", "origin", item["url"]])
            run(["git", "-C", path, "fetch", "--depth", "1", "origin", item["commit"]])
            run(["git", "-C", path, "checkout", "--detach", item["commit"]])
        actual = subprocess.check_output(
            ["git", "-C", str(path), "rev-parse", "HEAD"], text=True
        ).strip()
        if actual != item["commit"]:
            raise RuntimeError(f"{name} commit mismatch: {actual}")
        if item.get("submodules"):
            run(["git", "-C", path, "submodule", "update", "--init", "--recursive"])
        if item.get("patch"):
            patch = ROOT / "benchmark" / item["patch"]
            clean = (
                subprocess.run(
                    ["git", "-C", str(path), "apply", "--check", str(patch)], capture_output=True
                ).returncode
                == 0
            )
            if clean:
                run(["git", "-C", path, "apply", patch])
            elif subprocess.run(
                ["git", "-C", str(path), "apply", "--reverse", "--check", str(patch)],
                capture_output=True,
            ).returncode:
                raise RuntimeError(f"{name}: source differs from expected patch")
        actual_diff = subprocess.check_output(
            ["git", "-C", str(path), "diff", "--binary"], text=True
        ).strip()
        expected = (ROOT / "benchmark" / item["patch"]).read_text().strip() if item.get("patch") else ""
        if actual_diff != expected:
            raise RuntimeError(f"{name}: unrecorded source modifications")
    if a.fetch_only:
        return
    if not (EXT / "venv/bin/cmake").exists():
        run([sys.executable, "-m", "venv", "--system-site-packages", EXT / "venv"])
        run([EXT / "venv/bin/pip", "install", "cmake==3.31.10"])
    env = os.environ.copy()
    env["PATH"] = str(EXT / "venv/bin") + os.pathsep + env["PATH"]
    env["MAKEFLAGS"] = "-j1"
    env["CMAKE_BUILD_PARALLEL_LEVEL"] = "1"
    prefix = EXT / "deps"
    env["CMAKE_PREFIX_PATH"] = str(prefix) + os.pathsep + env.get("CMAKE_PREFIX_PATH", "")
    for name, opts in [
        (
            "gtsam",
            [
                "-DGTSAM_BUILD_TESTS=OFF",
                "-DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF",
                "-DGTSAM_BUILD_UNSTABLE=OFF",
                "-DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF",
                "-DGTSAM_USE_SYSTEM_EIGEN=ON",
                "-DGTSAM_WITH_TBB=OFF",
                "-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG",
            ],
        ),
        ("Livox-SDK2", []),
    ]:
        build = EXT / "deps-build" / ("livox" if name == "Livox-SDK2" else name)
        run(
            [
                "cmake",
                "-S",
                EXT / "src" / name,
                "-B",
                build,
                "-DCMAKE_INSTALL_PREFIX=" + str(prefix),
                "-DCMAKE_BUILD_TYPE=Release",
                *opts,
            ],
            env=env,
        )
        run(["cmake", "--build", build, "--parallel", "1"], env=env)
        run(["cmake", "--install", build], env=env)
    driver = EXT / "src/livox_ros_driver2"
    shutil.copy2(driver / "package_ROS2.xml", driver / "package.xml")
    shutil.copytree(driver / "launch_ROS2", driver / "launch", dirs_exist_ok=True)
    common = [
        "colcon",
        "build",
        "--executor",
        "sequential",
        "--cmake-args",
        "-DROS_EDITION=ROS2",
        "-DDISTRO_ROS=humble",
        "-DBUILD_TESTING=OFF",
        "-DFETCHCONTENT_UPDATES_DISCONNECTED=ON",
        "-DCMAKE_PREFIX_PATH=" + str(prefix),
    ]
    run(
        common[:2]
        + ["--base-paths", "src/livox_ros_driver2", "src/FAST_LIO", "src/kiss-icp/ros"]
        + common[2:],
        cwd=EXT,
        env=env,
    )
    # mapOptimization can exceed Jetson memory at -O2 even with a single job.
    run(
        common[:2]
        + ["--base-paths", "src/LIO-SAM"]
        + common[2:]
        + ["-DCMAKE_CXX_FLAGS_RELEASE=-O0 -DNDEBUG"],
        cwd=EXT,
        env=env,
    )


def lock_sources():
    root = Path(__file__).resolve().parents[1]
    repos = {}
    for p in sorted((root / "external/src").iterdir()):
        if not (p / ".git").exists():
            continue

        def git(*args):
            return subprocess.check_output(["git", "-C", str(p), *args], text=True).strip()

        repos[p.name] = {"url": git("remote", "get-url", "origin"), "commit": git("rev-parse", "HEAD")}
        diff = subprocess.check_output(["git", "-C", str(p), "diff", "--binary"], text=True)
        if diff:
            patch = Path(__file__).parent / (p.name + ".patch")
            patch.write_text(diff)
            repos[p.name]["patch"] = patch.name
        sub = git("submodule", "status")
        if sub:
            repos[p.name]["submodules"] = sub
    (root / "benchmark/sources.lock.json").write_text(json.dumps(repos, indent=2) + "\n")
    print(json.dumps(repos, indent=2))


if __name__ == "__main__":
    main()
