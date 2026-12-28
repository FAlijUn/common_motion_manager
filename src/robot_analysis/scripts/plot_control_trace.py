#!/usr/bin/env python3
"""Overlay hardware commands and the following measured states using their own timestamps."""
import argparse
from array import array
import csv
import math
from pathlib import Path
import sys


def read_trace(path, joints):
    with path.open(newline='') as source:
        # A running or abruptly killed process can leave a partial final record.
        records = csv.reader(line for line in source if line.endswith('\n') and not line.startswith('#'))
        header = next(records, [])
        if header[:3] != ['cmd_cycle', 'cmd_ns', 'state_ns']:
            raise ValueError(f'{path}: missing control trace header')
        keys = [name[4:] for name in header if name.startswith('cmd/')]
        selected = keys if not joints else []
        for joint in joints:
            matches = [k for k in keys if k == joint or k.rsplit('/', 1)[0] == joint]
            if not matches:
                raise ValueError(f'Unknown joint/interface {joint}. Available: {", ".join(keys)}')
            selected.extend(k for k in matches if k not in selected)
        columns = [(header.index('cmd/' + k), header.index('state/' + k)) for k in selected]
        series = [(array('d'), array('d')) for _ in selected]
        cmd_time, state_time = array('d'), array('d')
        origin = previous = None
        for row in records:
            if len(row) != len(header):
                raise ValueError(f'{path}: incomplete record at line {records.line_num}')
            cycle, cmd, state = map(int, row[:3])
            if origin is None:
                origin = cmd
            if previous is not None and cycle != previous + 1:
                cmd_time.append(math.nan)
                state_time.append(math.nan)
                for targets, measured in series:
                    targets.append(math.nan)
                    measured.append(math.nan)
            previous = cycle
            cmd_time.append((cmd - origin) * 1e-9)
            state_time.append((state - origin) * 1e-9)
            for (targets, measured), (ci, si) in zip(series, columns):
                targets.append(float(row[ci]))
                measured.append(float(row[si]))
    if not selected or not cmd_time:
        raise ValueError(f'{path}: no paired samples')
    return selected, series, cmd_time, state_time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', nargs='?', type=Path, help='CSV file or run directory (default: newest run in /tmp)')
    parser.add_argument('--joint', action='append', default=[], help='joint or joint/interface; repeat to select several')
    parser.add_argument('--output', type=Path, help='output figure (default: command_state.png beside CSV)')
    args = parser.parse_args()
    path = args.trace
    if path is None:
        path = max(Path('/tmp').glob('robot_control_trace_*/cycles.csv'),
                   key=lambda file: file.stat().st_mtime_ns, default=None)
        if path is None:
            parser.error('No control trace found in /tmp')
    if path.is_dir():
        path = path / 'cycles.csv'
    try:
        keys, series, cmd_time, state_time = read_trace(path, args.joint)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        cols = min(3, len(keys))
        rows = math.ceil(len(keys) / cols)
        fig, axes = plt.subplots(rows, cols, figsize=(5 * cols, 2.6 * rows), squeeze=False, sharex=True,
                                 constrained_layout=True)
        for ax, key, (targets, measured) in zip(axes.flat, keys, series):
            ax.step(cmd_time, targets, where='post', label='Previous command', linewidth=1.25)
            ax.plot(state_time, measured, '--', label='Next state', linewidth=1)
            ax.set_title(key, fontsize=10)
            ax.grid(alpha=0.25)
        for ax in list(axes.flat)[len(keys):]:
            ax.set_visible(False)
        axes.flat[0].legend(fontsize=8)
        fig.supxlabel('Elapsed time (s)')
        output = args.output or path.with_name('command_state.png')
        fig.savefig(output, dpi=140)
        plt.close(fig)
        print(f'{path} -> {output}')
    except (OSError, ImportError, ValueError, csv.Error) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
