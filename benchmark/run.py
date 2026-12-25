"""Collect GH02 data, replay estimators sequentially or evaluate completed studies."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

from benchlib.paths import CASES, MAP, METHODS, PROFILE, ROBOT, RUN, digest, read, recorded_bag, study_state

ROOT = Path(__file__).resolve().parents[1]
TRIAL = ROOT / 'benchmark/benchlib/benchmark.py'


def reusable(folder, label, bag):
    if not (folder / 'manifest.json').exists():
        return False
    meta = read(folder / 'manifest.json')
    if meta['status'] != 'completed':
        return False
    if label == 'capture':
        return (folder / 'bag/metadata.yaml').exists()
    if (folder / "play.log").exists() and "Message queue starved" in (folder / "play.log").read_text():
        return False
    provenance = folder / 'provenance.json'
    if not provenance.is_file():
        return False
    files = read(provenance)['robot_files_sha256']
    for relative in ('src/livox_cloud_to_scan.cpp', 'src/cloud_xyz.hpp', 'src/estimator_adapter.cpp',
                     'config/amcl.yaml', 'launch/estimator.launch.py',
                     'launch/navigation.launch.py', 'launch/benchmark.launch.py'):
        path = ROBOT / relative
        if files.get(str(path.relative_to(ROOT))) != digest(path):
            return False
    config = folder / 'config' / f'{label}.yaml'
    metrics = folder / 'metrics.json'
    return (
        metrics.exists() and config.exists()
        and read(metrics)['methods']['estimate']['status'] == 'ok'
        and meta.get('amcl_config_sha256') == digest(PROFILE)
        and meta.get('map_sha256') == digest(MAP)
        and digest(config) == digest(ROBOT / 'config' / config.name)
        and recorded_bag(meta['args']['dataset']) == bag
    )


class Study:
    def __init__(self, case):
        self.out = RUN / CASES[case]
        self.out.mkdir(parents=True, exist_ok=True)
        self.path = self.out / 'state.json'
        self.state = study_state(self.path) if self.path.exists() else {
            'runs': {}, 'started': time.strftime('%Y-%m-%d %H:%M:%S')
        }

    def save(self, phase):
        self.state['phase'] = phase
        tmp = self.path.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.state, indent=2))
        tmp.replace(self.path)

    def trial(self, label, bag=None):
        runs = self.state['runs']
        if label in runs and reusable(Path(runs[label]), label, bag):
            print('Reusing', runs[label], flush=True)
            return Path(runs[label])
        args = ['collect', 'lidar_imu_drive', '--greenhouse'] if bag is None else [
            'replay', str(bag), label, '--reference-map', str(MAP.with_suffix('.yaml')),
            '--amcl-config', str(PROFILE), '--play-delay', '2'
        ]
        self.save(label)
        log = self.out / (label + '.log')
        print('Starting', label, flush=True)
        with log.open('w') as stream:
            result = subprocess.run([sys.executable, TRIAL, *args], cwd=ROOT,
                                    stdout=stream, stderr=subprocess.STDOUT)
        paths = [line[4:] for line in log.read_text().splitlines() if line.startswith('RUN ')]
        if result.returncode or not paths:
            raise RuntimeError(f'{label} failed. See {log}')
        folder = Path(paths[-1])
        runs[label] = str(folder)
        self.state.get('errors', {}).pop(label, None)
        self.save(label)
        return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--method', choices=METHODS)
    parser.add_argument('--evaluate', action='store_true', help='Recompute all paired CSVs')
    args = parser.parse_args()
    if args.evaluate:
        if args.method:
            parser.error('Evaluation requires all four methods')
        from benchlib.evaluation import evaluate
        evaluate()
        return
    study = Study('gyro')
    bag = study.trial('capture') / 'bag'
    for method in ([args.method] if args.method else METHODS):
        try:
            study.trial(method, bag)
        except Exception as exc:
            study.state.setdefault('errors', {})[method] = str(exc)
            study.save('failed_' + method)
            print(exc, file=sys.stderr)
    complete = all(m in study.state['runs'] for m in METHODS) and not study.state.get('errors')
    study.save('replays_complete' if complete else 'partial')
    if study.state.get('errors'):
        sys.exit('Incomplete replays. See ' + str(study.path))


if __name__ == '__main__':
    main()
