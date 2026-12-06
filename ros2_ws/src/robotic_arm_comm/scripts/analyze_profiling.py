#!/usr/bin/env python3
"""Analyze control loop profiling CSV data and generate plots."""

import argparse
import csv
from pathlib import Path

import numpy as np


def load_csv(path: str) -> list[dict]:
    rows = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({k: float(v) for k, v in row.items()})
    return rows


def print_summary(rows: list[dict], label: str):
    if not rows:
        print(f'No data for {label}')
        return

    period = np.array([r['period_mean_ms'] for r in rows])
    read_dur = np.array([r['read_mean_ms'] for r in rows])
    write_dur = np.array([r['write_mean_ms'] for r in rows])
    cycle_dur = np.array([r['cycle_mean_ms'] for r in rows])
    io_util = np.array([r['io_utilization_percent'] for r in rows])
    cycle_util = np.array([r['cycle_utilization_percent'] for r in rows])
    missed = np.array([r['missed_deadlines'] for r in rows])
    total = np.array([r['total_cycles'] for r in rows])

    deadline_rate = 0.0
    if total[-1] > 0:
        deadline_rate = missed[-1] / total[-1] * 100

    print(f'\n=== {label} ===')
    print(f'  Samples: {len(rows)}')
    print(f'  Total cycles: {int(total[-1])}')
    print(f'  Deadline misses: {int(missed[-1])} ({deadline_rate:.2f}%)')
    print(
        f'  Period (ms):   mean={period.mean():.4f}  min={period.min():.4f}  '
        f'max={period.max():.4f}  std={period.std():.4f}'
    )
    print(
        f'  Read (ms):     mean={read_dur.mean():.4f}  min={read_dur.min():.4f}  '
        f'max={read_dur.max():.4f}'
    )
    print(
        f'  Write (ms):    mean={write_dur.mean():.4f}  min={write_dur.min():.4f}  '
        f'max={write_dur.max():.4f}'
    )
    print(
        f'  Cycle (ms):    mean={cycle_dur.mean():.4f}  min={cycle_dur.min():.4f}  '
        f'max={cycle_dur.max():.4f}'
    )
    print(f'  IO util (%):   mean={io_util.mean():.2f}')
    print(f'  Cycle util (%): mean={cycle_util.mean():.2f}')

    if 'cpu_percent' in rows[0]:
        cpu = np.array([r['cpu_percent'] for r in rows])
        print(f'  CPU (%):        mean={cpu.mean():.1f}  max={cpu.max():.1f}')


def generate_plots(rows: list[dict], output_dir: str):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib not available; skipping plots')
        return

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)

    period = np.array([r['period_mean_ms'] for r in rows])
    read_dur = np.array([r['read_mean_ms'] for r in rows])
    write_dur = np.array([r['write_mean_ms'] for r in rows])
    cycle_dur = np.array([r['cycle_mean_ms'] for r in rows])
    io_util = np.array([r['io_utilization_percent'] for r in rows])
    cycle_util = np.array([r['cycle_utilization_percent'] for r in rows])
    has_cpu = 'cpu_percent' in rows[0]
    cpu = np.array([r['cpu_percent'] for r in rows]) if has_cpu else None
    expected = rows[0]['expected_period_ms']
    x = np.arange(len(rows))

    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)

    axes[0].plot(x, period, label='Period')
    axes[0].axhline(expected, color='r', linestyle='--', label=f'Expected ({expected} ms)')
    axes[0].set_ylabel('Period (ms)')
    axes[0].legend()
    axes[0].set_title('Control Loop Period')

    axes[1].plot(x, read_dur, label='Read')
    axes[1].plot(x, write_dur, label='Write')
    axes[1].plot(x, cycle_dur, label='Cycle')
    axes[1].set_ylabel('Duration (ms)')
    axes[1].legend()
    axes[1].set_title('Read / Write / Cycle Duration')

    axes[2].plot(x, io_util, label='IO Utilization')
    axes[2].plot(x, cycle_util, label='Cycle Utilization')
    if has_cpu:
        axes[2].plot(x, cpu, label='CPU Usage', linestyle='--')
    axes[2].set_ylabel('Utilization / CPU (%)')
    axes[2].set_xlabel('Sample')
    axes[2].legend()
    axes[2].set_title('Utilization')

    fig.tight_layout()
    fig.savefig(out / 'control_loop_profiling.png', dpi=150)
    plt.close(fig)

    # Histogram of period
    fig2, ax2 = plt.subplots(figsize=(8, 5))
    ax2.hist(period, bins=50, edgecolor='black')
    ax2.axvline(expected, color='r', linestyle='--', label=f'Expected ({expected} ms)')
    ax2.set_xlabel('Period (ms)')
    ax2.set_ylabel('Count')
    ax2.set_title('Period Distribution')
    ax2.legend()
    fig2.tight_layout()
    fig2.savefig(out / 'period_histogram.png', dpi=150)
    plt.close(fig2)

    print(f'\nPlots saved to {out}')


def main():
    parser = argparse.ArgumentParser(description='Analyze control loop profiling data')
    parser.add_argument('paths', nargs='+', help='CSV file(s) to analyze')
    parser.add_argument('--plot', action='store_true', help='Generate plots')
    parser.add_argument(
        '--output-dir',
        default=None,
        help='Directory for plots (default: same as CSV)',
    )
    args = parser.parse_args()

    for path in args.paths:
        rows = load_csv(path)
        label = Path(path).stem
        print_summary(rows, label)

        if args.plot:
            output_dir = args.output_dir or str(Path(path).parent)
            generate_plots(rows, output_dir)


if __name__ == '__main__':
    main()
