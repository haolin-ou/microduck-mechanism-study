"""Compare startup command profiles under the original MicroDuck acceptance rules."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from types import SimpleNamespace

from validate import CONTROL_DT, ROOT, SHELL_INITIAL, _runs, np, run_trial, sha


@dataclass(frozen=True)
class CommandProfile:
    heading_delay_s: float = 0.
    heading_ramp_s: float = 0.
    launch_speed_m_s: float = .3
    launch_duration_s: float = 0.

    def __call__(self, elapsed, forward_speed, yaw_rate):
        if elapsed < self.launch_duration_s:
            forward_speed = self.launch_speed_m_s
        if elapsed < self.heading_delay_s:
            yaw_rate = 0.
        elif self.heading_ramp_s:
            yaw_rate *= min(1., (elapsed - self.heading_delay_s) / self.heading_ramp_s)
        return forward_speed, yaw_rate


EXTRA_INITIAL_VELOCITIES = {
    3: (.025, .025, .015),
    4: (-.025, -.025, -.015),
    5: (.015, -.035, -.025),
    6: (-.015, .035, .025),
}


def measures(path):
    with np.load(path) as trace:
        command = trace['command']
        walk = np.flatnonzero(command[:, 0] > 0)
        first = walk[0]
        x, y = trace['qpos'][:, :2].T
        prepared = first - 1
        t = trace['t'] - trace['t'][prepared]
        dx = x[walk] - x[prepared]
        clearance, contact = trace['clearance'][walk], trace['contact'][walk]
        events = []
        touchdown_advances = []
        for leg in range(2):
            valid = (clearance[:, leg] > .003) & contact[:, 1 - leg]
            for start, end in _runs(valid):
                if end - start < 2:
                    continue
                events.append(t[walk[start]])
                subsequent = np.flatnonzero(contact[end:, leg])
                if len(subsequent):
                    foot_x = trace['foot_xy'][walk, leg, 0]
                    touchdown_advances.append(float(foot_x[end + subsequent[0]] - foot_x[start - 1 if start else start]))
        advancing = dx >= .05
        arrival = next((float(t[walk[start]]) for start, end in _runs(advancing)
                        if end - start >= round(.5 / CONTROL_DT)), None)
        edges = np.arange(0., round(t[walk[-1]]) + .01, 2.)
        speeds = np.diff(np.interp(edges, t, x)) / 2.
        steady = speeds[edges[:-1] >= 8.]
        # Unwrap across the signed-angle branch cut, then measure relative to initial yaw.
        yaw = np.unwrap(trace['yaw'])
        peak_yaw = np.degrees(np.max(np.abs(yaw - yaw[0])))
        return dict(first_single_support_s=min(events, default=None),
                    sustained_5cm_s=arrival, speed_2s_m_s=speeds.tolist(),
                    speed_std_2s_m_s=float(np.std(speeds)),
                    speed_8_20_mean_m_s=float(np.mean(steady)),
                    speed_8_20_std_m_s=float(np.std(steady)),
                    median_touchdown_advance_m=float(np.median(touchdown_advances)) if touchdown_advances else None,
                    confirmed_touchdowns=len(touchdown_advances),
                    peak_abs_yaw_deg=float(peak_yaw),
                    final_lateral_m=float(y[-1] - y[0]),
                    peak_abs_lateral_m=float(np.max(np.abs(y - y[0]))))


def evaluate(task):
    label, case, profile, seed = task
    args = SimpleNamespace(source=ROOT / 'sources/model',
                           policy=ROOT / 'sources/policy/hf-policies-v5-velstand.onnx',
                           duration=20., speed=.3, heading_gain=2., heading_limit=.6,
                           label=label)
    result = run_trial(args, seed, SHELL_INITIAL if case == 'shell' else None,
                       command_profile=profile,
                       initial_angular_velocity=EXTRA_INITIAL_VELOCITIES.get(seed))
    folder = ROOT / 'results' / label
    result.update(command_profile=asdict(profile), profile_runner_sha256=sha(__file__),
                  **measures(folder / f'trial_{seed}.npz'))
    (folder / f'trial_{seed}.json').write_text(json.dumps(result, indent=2), encoding='utf8')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True, help='Prefix for fresh result directories.')
    parser.add_argument('--seeds', nargs='+', type=int, choices=range(7), default=[0])
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--profile', nargs=5, action='append', required=True,
                        metavar=('NAME', 'DELAY_S', 'RAMP_S', 'LAUNCH_M_S', 'LAUNCH_S'))
    args = parser.parse_args()
    names = [name for name, *_ in args.profile]
    for name in [args.label, *names]:
        if not name or not all(c.isascii() and (c.isalnum() or c in '_-') for c in name):
            parser.error('Labels and profile names must use letters, digits, underscores or hyphens.')
    if len(set(names)) != len(names) or len(set(args.seeds)) != len(args.seeds) or args.workers <= 0:
        parser.error('Profile names and seeds must be unique. Workers must be positive.')
    groups = {}
    for name, *values in args.profile:
        try:
            delay, ramp, speed, launch = map(float, values)
        except ValueError:
            parser.error('Profile parameters must be numbers.')
        if not all(map(math.isfinite, (delay, ramp, speed, launch))) or not (
            0 <= delay <= 10 and 0 <= ramp <= 5 and 0 < speed <= .5 and 0 <= launch <= 5
        ):
            parser.error('Profile parameters are outside the bounded experimental envelope.')
        for case in ('baseline', 'shell'):
            label = f'{args.label}_{name}_{case}'
            if (ROOT / 'results' / label).exists():
                parser.error(f'Result directory already exists: {label}')
            groups[label] = [(label, case, CommandProfile(delay, ramp, speed, launch), seed) for seed in args.seeds]
    tasks = [task for group in groups.values() for task in group]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(evaluate, tasks))
    for label, group in groups.items():
        subset, results = results[:len(group)], results[len(group):]
        summary = dict(passed=sum(row['passed'] for row in subset), trials=len(subset), results=subset)
        (ROOT / 'results' / label / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf8')
        print(f'{label}: {summary["passed"]}/{summary["trials"]} passed', flush=True)


if __name__ == '__main__':
    main()
