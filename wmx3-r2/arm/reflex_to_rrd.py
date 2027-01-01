"""Show how the arm reacted to the box, from CSV files of record_cycles and reflex_box.py.

Usage: python reflex_to_rrd.py <movensys-manipulator directory> <pace> <CSV file> ...
       python reflex_to_rrd.py <movensys-manipulator directory> <pace> <five CSV files> <new RRD file>
       python reflex_to_rrd.py <movensys-manipulator directory> <pace> <CSV file> ... --csv <directory>
The first form prints the values. The second form also makes a Rerun recording of five runs in the order blind stay, wait stay, brake stay,
wait search, brake search, and the third one a small CSV file for each file.
The time is 0 when the box appears.
"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import repeat
from pathlib import Path

import numpy as np

from box_to_rrd import surface
from dodge_to_rrd import CYCLE, STEP, eye
from model import ASSETS
from moving_to_rrd import DELAY, record, show, trace

NAMES = 'Wait without a check', 'Check, then wait or brake', 'Brake first', 'Check, and keep looking', 'Brake first, and keep looking'
COLORS = (240, 120, 20), (200, 60, 140), (150, 115, 30), (50, 110, 200), (40, 160, 80)


def spare(run):
    """After the box appears: the shortest time until the arm would touch it if it came closer at the same speed [s], and the mean speed of the tip [m/s]."""
    after = run['seconds'][::STEP] >= 0
    closing = -np.gradient(run['gaps'], STEP * CYCLE)  # [mm/s]
    times = np.where(closing > 5, run['gaps'] / np.maximum(closing, 5), np.inf)
    speeds = np.linalg.norm(np.diff(run['tips'], axis=0), axis=1) / (STEP * CYCLE)
    return times[after].min(), speeds[after[1:]].mean()


if __name__ == '__main__':
    arguments = sys.argv[1:]
    output = Path(arguments.pop()) if arguments and arguments[-1].endswith('.rrd') else None
    directory = Path(arguments.pop()) if len(arguments) > 1 and arguments[-2] == '--csv' else None
    if directory:
        arguments.pop()
    if len(arguments) < 3 or (output and len(arguments) != 7):
        raise SystemExit(__doc__)
    model, pace, paths = Path(arguments[0]), float(arguments[1]), arguments[2:]
    if output and output.exists():
        raise SystemExit(f'Output exists: {output}')
    links = [surface(model / ASSETS / f'Link{i}.STL') for i in range(1, 7)]
    with ProcessPoolExecutor() as pool:
        runs = list(pool.map(trace, paths, repeat(links), repeat(0), repeat(DELAY / pace)))
    for path, run in zip(paths, runs):
        show(path, run)
        print('  {:.2f} s to contact at the closest call, tip at {:.2f} m/s on average'.format(*spare(run)))
        if directory:
            with open(directory / f'arm-reflex-{Path(path).name}', 'x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', *(f'joint{i}_rad' for i in range(1, 7)), 'distance_mm', 'max_joint_speed_rad_s', 'max_joint_acceleration_rad_s2'])
                for i, gap in zip(range(0, len(run['angles']), STEP), run['gaps']):
                    writer.writerow([f"{run['seconds'][i]:.3f}", *(f'{a:.5f}' for a in run['angles'][i]), f'{gap:.1f}', f"{run['velocity'][i]:.4f}", f"{run['acceleration'][i]:.3f}"])
    if output:
        import rerun as rr
        import rerun.blueprint as rrb

        roots = [f'run{i}' for i in range(1, 6)]
        with rr.RecordingStream('wmx3-r2-arm-reflex') as stream:
            stream.save(output)
            record(stream, runs, 0, model, NAMES, 20, roots, COLORS)
            views = [rrb.Spatial3DView(origin=root, name=f'{k}. {name} ({color})', line_grid=rrb.LineGrid3D(spacing=0.1), eye_controls=eye())
                     for k, (root, name, color) in enumerate(zip(roots, NAMES, ('orange', 'pink', 'brown', 'blue', 'green')), 1)]
            plots = rrb.Vertical(rrb.TimeSeriesView(origin='speed', name='Speed of the fastest joint [rad/s]', plot_legend=rrb.PlotLegend(visible=False)),
                                 rrb.TimeSeriesView(origin='distance', name='Distance between the arm and the box [mm]', plot_legend=rrb.PlotLegend(visible=False)))
            stream.send_blueprint(rrb.Blueprint(
                rrb.Vertical(rrb.Horizontal(*views[:3]), rrb.Horizontal(*views[3:], plots)),
                rrb.TimePanel(state='collapsed', loop_mode='all', playback_speed=0.25),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
