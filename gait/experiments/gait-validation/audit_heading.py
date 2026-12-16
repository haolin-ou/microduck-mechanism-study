import argparse
from pathlib import Path
import json

from validate import ROOT, np


def main():
    parser = argparse.ArgumentParser(description='Audit heading from the twelve published traces')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = {}
    labels = ['baseline_20s', 'shell_initial_20s', 'baseline_heading_20s', 'shell_heading_20s']
    for label in labels:
        output[label] = []
        for seed in range(3):
            with np.load(ROOT / 'results' / label / f'trial_{seed}.npz') as trace:
                walking = trace['command'][:, 0] > 0
                angle = trace['yaw'] - trace['yaw'][0]
                error = np.degrees(np.arctan2(np.sin(angle), np.cos(angle)))
                support = (trace['contact'] & (trace['clearance'][:, ::-1] > .003)).any(axis=1) & walking
                onset = float(trace['t'][support][0] - trace['t'][walking][0]) if support.any() else None
                output[label].append(dict(seed=seed, peak_walk_heading_error_deg=float(np.abs(error[walking]).max()),
                                          peak_full_heading_error_deg=float(np.abs(error).max()),
                                          terminal_commanded_heading_error_deg=float(error[walking][-1]),
                                          final_full_heading_error_deg=float(error[-1]),
                                          first_confirmed_single_support_after_command_s=onset,
                                          peak_yaw_command_rad_s=float(np.abs(trace['command'][:, 2]).max())))
    with args.output.open('x', encoding='utf8') as file:
        json.dump(output, file, indent=2)


if __name__ == '__main__':
    main()
