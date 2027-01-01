"""Show how much the plate tilted, from CSV files of record_cycles and level_plate.py or level_smooth.py.

Usage: python level_to_rrd.py <movensys-manipulator directory> <CSV file> ...
       python level_to_rrd.py <movensys-manipulator directory> <CSV without a condition> <CSV of a level plate> <new RRD file>
       python level_to_rrd.py <movensys-manipulator directory> <CSV of a plan> <CSV of a round path> --speed <new RRD file>
       python level_to_rrd.py <movensys-manipulator directory> <CSV file> ... --csv <directory>
The first form prints the values. The second form also makes a Rerun recording with the tilt, and the third one with the speed of the hand.
The last form makes a small CSV file for each file.
Only the last motion counts. The printed values use every cycle (1 ms), and the files hold every tenth one. "felt" is the angle between
the plate and what a thing at the center of its upper side feels as down: gravity and the acceleration of that point.
"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import repeat
from pathlib import Path

import numpy as np

from box_to_rrd import BOX_CENTER, BOX_SIZE, distance, surface
from dodge_to_rrd import BLUE, CYCLE, GREEN, ORANGE, eye
from kinematics import flange
from model import ASSETS, log_arm

STEP = 10  # Cycles between two samples in the files.
PLATE_SIZE, PLATE_CENTER = np.array([0.12, 0.12, 0.02]), np.array([0.0, 0.0, 0.03])  # As in level_plate.py.
TOP = PLATE_CENTER - [0, 0, PLATE_SIZE[2] / 2]  # The hand points down, so the upper side is the one near the flange.
# The names of the two arms, the name of the plot, and its values.
TILT = ('No condition (orange)', 'Tilt of 5 deg or less (green)'), 'Tilt of the plate [deg]', 'tilt'
SPEED = ('Plan of MoveIt 2 (orange)', 'Rounded off (green)'), 'Speed of the hand [m/s]', 'speed'


def trace(path, links):
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row if x] for row in list(csv.reader(f))[1:]])
    still = np.flatnonzero(np.abs(rows[:, 7:13]).max(axis=1) < 1e-6)
    last = np.flatnonzero(np.diff(still) > 1000)[-1]  # The last motion of more than a second.
    angles = rows[still[last]:still[last + 1] + 1, 1:7]
    poses = [flange(a)[:2] for a in angles]
    tips, down = np.array([p for p, _ in poses]), np.array([r[:, 2] for _, r in poses])
    path = lambda point: np.array([p + r @ point for p, r in poses])
    felt = lambda point: between(-down, np.gradient(np.gradient(path(point), axis=0), axis=0) / CYCLE**2 + [0, 0, 9.81])
    between = lambda a, b: np.degrees(np.arccos(np.clip((a * b).sum(axis=1) / np.linalg.norm(a, axis=1) / np.linalg.norm(b, axis=1), -1, 1)))
    corners = np.array(np.meshgrid(*(np.linspace(-s / 2, s / 2, 7) for s in PLATE_SIZE))).reshape(3, -1).T + PLATE_CENTER
    outside = [np.abs(p + corners @ r.T - BOX_CENTER) - BOX_SIZE / 2 for p, r in poses]
    every = {'angles': angles, 'tips': tips, 'speed': np.linalg.norm(np.gradient(tips, axis=0), axis=1) / CYCLE,
             'tilt': between(-down, np.array([[0, 0, 1.0]])), 'felt': felt(TOP),
             'plate': np.array([np.linalg.norm(np.maximum(o, 0), axis=1).min() for o in outside]) * 1000}
    edge = max(felt(TOP + [x, y, 0]).max() for x in (-PLATE_SIZE[0] / 2, PLATE_SIZE[0] / 2) for y in (-PLATE_SIZE[1] / 2, PLATE_SIZE[1] / 2))
    run = {key: value[::STEP] for key, value in every.items()}
    return run | {'seconds': np.arange(len(run['angles'])) * STEP * CYCLE, 'arm': np.array([distance(links, a) for a in run['angles']]),
                  'most': (every['tilt'].max(), every['felt'].max(), edge, every['plate'].min())}


def record(stream, model, runs, view):
    import rerun as rr

    names, _, key = view
    end = max(run['seconds'][-1] for run in runs) + 0.5
    for root, name, run, color in zip(('left', 'right'), names, runs, (ORANGE, GREEN)):
        times = np.arange(0, end, 0.02)
        rows = np.minimum(np.arange(len(times)) * 2, len(run['angles']) - 1)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, times, run['angles'][rows], root)
        hand = root + '/link0' + ''.join(f'/link{i}' for i in range(1, 7))
        stream.log(f'{hand}/plate', rr.Boxes3D(sizes=[PLATE_SIZE], centers=[PLATE_CENTER], colors=(225, 190, 60), fill_mode='solid'), static=True)
        stream.log(f'{root}/box', rr.Boxes3D(sizes=[BOX_SIZE], centers=[BOX_CENTER], colors=BLUE, fill_mode='solid'), static=True)
        stream.log(f'{root}/points', rr.Points3D(run['tips'][[0, -1]], radii=0.01, colors=(110, 115, 125), labels=['start', 'goal'], show_labels=True), static=True)
        for i, t in zip(rows, times):
            stream.set_time('time', duration=t)
            stream.log(f'{root}/path', rr.LineStrips3D([run['tips'][:i + 2]], colors=color, radii=0.004))
        stream.log(f'{key}/{root}', rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
        stream.send_columns(f'{key}/{root}', indexes=[rr.TimeColumn('time', duration=run['seconds'])], columns=rr.Scalars.columns(scalars=run[key]))


if __name__ == '__main__':
    arguments = sys.argv[1:]
    output = Path(arguments.pop()) if arguments and arguments[-1].endswith('.rrd') else None
    view = SPEED if '--speed' in arguments else TILT
    arguments = [a for a in arguments if a != '--speed']
    directory = Path(arguments.pop()) if len(arguments) > 1 and arguments[-2] == '--csv' else None
    if directory:
        arguments.pop()
    if len(arguments) < 2 or (output and len(arguments) != 3):
        raise SystemExit(__doc__)
    if output and output.exists():
        raise SystemExit(f'Output exists: {output}')
    model, paths = Path(arguments[0]), arguments[1:]
    links = [surface(model / ASSETS / f'Link{i}.STL') for i in range(1, 7)]
    with ProcessPoolExecutor() as pool:
        runs = list(pool.map(trace, paths, repeat(links)))
    for path, run in zip(paths, runs):
        print(f"{Path(path).name}: {run['seconds'][-1]:.2f} s, tilt up to {run['most'][0]:.2f} deg, felt up to {run['most'][1]:.2f} deg ({run['most'][2]:.2f} at the corners), "
              f"nearest {run['arm'].min():.0f} mm (arm), {run['most'][3]:.0f} mm (plate)")
        if directory:
            with open(directory / f'arm-{Path(path).name}', 'x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', *(f'joint{i}_rad' for i in range(1, 7)), 'tilt_deg', 'felt_tilt_deg', 'arm_to_box_mm', 'plate_to_box_mm'])
                for i, t in enumerate(run['seconds']):
                    writer.writerow([f'{t:.2f}', *(f'{a:.5f}' for a in run['angles'][i]), *(f'{run[key][i]:.2f}' for key in ('tilt', 'felt', 'arm', 'plate'))])
    if output:
        import rerun as rr
        import rerun.blueprint as rrb

        with rr.RecordingStream('wmx3-r2-arm-level') as stream:
            stream.save(output)
            record(stream, model, runs, view)
            views = [rrb.Spatial3DView(origin=root, name=name, line_grid=rrb.LineGrid3D(spacing=0.1), eye_controls=eye())
                     for root, name in zip(('left', 'right'), view[0])]
            stream.send_blueprint(rrb.Blueprint(
                rrb.Vertical(rrb.Horizontal(*views), rrb.TimeSeriesView(origin=view[2], name=view[1], plot_legend=rrb.PlotLegend(visible=False)),
                             row_shares=[2, 1]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
