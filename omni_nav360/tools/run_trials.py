"""
Batch evaluation: many runs on random layouts without any window, with a summary.

One headless launch performs all runs (the supervisor re-arranges the world
between them); this tool waits for it and turns ``session_summary.json`` into
``summary.md`` / ``summary.csv``.

Usage::

    ros2 run omni_nav360 run_trials --runs 20
    ros2 run omni_nav360 run_trials --runs 10 --scene blocks --seed 100
"""

import argparse
import csv
from datetime import datetime
import json
import os
import signal
import subprocess

COLUMNS = ['run', 'seed', 'success', 'collisions', 'min_clearance_m', 'time_s', 'distance_m',
           'reference_path_m', 'path_efficiency', 'final_error_m', 'total_rotation_deg',
           'start_yaw_deg', 'plans', 'vision_range_mae_m', 'vision_detection_rate', 'reason']


def fmt(v):
    if isinstance(v, bool):
        return 'yes' if v else 'NO'
    return '-' if v is None else str(v)


def write_summary(payload: dict, out_dir: str, scene: str) -> str:
    stats, runs = payload['statistics'], payload['runs']
    lines = [
        '# 360-degree visual navigation - batch evaluation',
        '',
        f'*{datetime.now().isoformat(timespec="seconds")}, scene "{scene}", {len(runs)} runs, '
        f'every run on a new random layout with a random start heading*',
        '',
        '| ' + ' | '.join(COLUMNS) + ' |',
        '|' + '---|' * len(COLUMNS),
    ]
    lines += ['| ' + ' | '.join(fmt(r.get(c)) for c in COLUMNS) + ' |' for r in runs]
    lines += [
        '',
        f'* **success rate: {stats["successes"]}/{stats["runs"]} '
        f'({stats["success_rate_percent"]:.0f} %)**, collisions in total: {stats["collisions"]}',
        f'* minimum real clearance over all runs: {stats["min_clearance_m"]} m '
        f'(mean of per-run minima {stats["mean_min_clearance_m"]} m)',
        f'* mean time {stats["mean_time_s"]} s, mean path efficiency '
        f'{stats["mean_path_efficiency"]}, mean speed {stats["mean_speed_mps"]} m/s, '
        f'mean stopping error {stats["mean_final_error_m"]} m',
        f'* largest total heading change of a run: {stats["max_total_rotation_deg"]} deg',
        f'* vision: mean range error {stats["vision_range_mae_m"]} m, detection rate '
        f'{stats["vision_detection_rate"]}, phantom rate {stats["vision_phantom_rate"]}',
    ]
    text = '\n'.join(lines) + '\n'
    with open(os.path.join(out_dir, 'summary.md'), 'w') as f:
        f.write(text)
    with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(runs)
    return text


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--runs', type=int, default=10)
    p.add_argument('--seed', type=int, default=1, help='seed of the first run (run k: seed+k-1)')
    p.add_argument('--scene', default='room', choices=['room', 'blocks'])
    p.add_argument('--obstacles', type=int, default=None, help='pieces per layout')
    p.add_argument('--timeout', type=float, default=None,
                   help='wall-clock limit for everything [s] (default 150 s per run)')
    p.add_argument('--out', default=os.path.expanduser(
        f'~/.ros/omni_nav360/trials/{datetime.now().strftime("%Y%m%d_%H%M%S")}'))
    args = p.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    summary_file = os.path.join(args.out, 'session_summary.json')
    if os.path.exists(summary_file):
        os.remove(summary_file)

    cmd = ['ros2', 'launch', 'omni_nav360', 'bringup.launch.py', f'seed:={args.seed}',
           f'runs:={args.runs}', f'scene:={args.scene}', 'headless:=true', 'rviz:=false',
           'auto_exit:=true', f'results_dir:={args.out}']
    if args.obstacles:
        cmd.append(f'obstacles:={args.obstacles}')
    print(f'Running {args.runs} runs (scene {args.scene}, seeds {args.seed}..'
          f'{args.seed + args.runs - 1}) - results in {args.out}', flush=True)
    limit = args.timeout or 150.0 * args.runs
    with open(os.path.join(args.out, 'launch.log'), 'w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            proc.wait(timeout=limit)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
    subprocess.run(['pkill', '-f', f'gz sim .*world_{args.scene}_seed{args.seed}.sdf'],
                   check=False)

    if not os.path.isfile(summary_file):
        print('No session summary was written - see launch.log')
        return 2
    with open(summary_file) as f:
        payload = json.load(f)
    print()
    print(write_summary(payload, args.out, args.scene))
    print(f'Results in {args.out}')
    ok = payload['statistics']['successes'] == payload['statistics']['runs']
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
