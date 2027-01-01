"""Show how close the arm came to the moving box, from CSV files of record_cycles and moving_box.py.

Usage: python moving_to_rrd.py <movensys-manipulator directory> <speed of the box in m/s> <CSV file> ...
       python moving_to_rrd.py <movensys-manipulator directory> <speed of the box in m/s> <CSV "again"> <CSV "ahead"> <new RRD file>
       python moving_to_rrd.py <movensys-manipulator directory> <speed of the box in m/s> <CSV file> ... --csv <directory>
The first form prints the values. The second form also makes a Rerun recording, and the third one a small CSV file for each file.
The time is 0 when the box appears, 0.8 s after the start of the motion.
"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import repeat
from pathlib import Path

import numpy as np

from box_to_rrd import BOX_CENTER, BOX_SIZE, distance, surface
from dodge_to_rrd import BLUE, CYCLE, GREEN, ORANGE, RED, STEP, eye
from kinematics import flange, solve
from model import ASSETS, log_arm

DELAY = 0.8  # Seconds until the box.


READY = np.radians([0, 0, -90, 0, 90, 0])  # As in move_arm.py.


def center(speed, t):
    return BOX_CENTER + [0, speed * t, 0]


def trace(path, links, speed, delay=DELAY):
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    start = solve(np.array([0.33, 0.25, 0.25]), flange(READY)[1], READY) + [1.1, 0, 0, 0, 0, 0]  # As in moving_box.py.
    moving = np.abs(rows[:, 7:13]).max(axis=1) > 1e-6
    first = np.flatnonzero(~moving & (np.abs(rows[:, 1:7] - start).max(axis=1) < 1e-3))[-1]
    last = np.flatnonzero(moving)[-1]
    angles = rows[first:last + 2, 1:7]
    seconds = np.arange(len(angles)) * CYCLE - delay
    velocity, acceleration = (np.abs(np.diff(angles, n=n, axis=0)).max(axis=1) / CYCLE**n for n in (1, 2))
    gaps = np.array([distance(links, a, ((BOX_SIZE, center(speed, max(t, 0))),)) for a, t in zip(angles[::STEP], seconds[::STEP])])
    return {'seconds': seconds, 'angles': angles, 'velocity': np.r_[0, velocity], 'acceleration': np.r_[0, acceleration, 0], 'gaps': gaps,
            'after': gaps[seconds[::STEP] >= 0], 'still': int((velocity[2:-2] < 1e-5).sum()), 'tips': np.array([flange(a)[0] for a in angles[::STEP]])}


def show(path, run):
    print(f"{Path(path).name}: {run['seconds'][-1]:.2f} s to the goal, still for {run['still']} ms, nearest {run['after'].min():.1f} mm "
          f"at {run['after'].argmin() * STEP * CYCLE:.2f} s, up to {run['velocity'].max():.2f} rad/s, {run['acceleration'].max():.1f} rad/s^2", flush=True)


def record(stream, runs, speed, model, names=('where the box is now', 'where the box will be'), step=20, roots=('left', 'right'), colors=(ORANGE, GREEN)):
    """One pose every step cycles. The goal is where the last run ends."""
    import rerun as rr

    end = max(run['seconds'][-1] for run in runs) + 0.5
    for root, name, run, color in zip(roots, names, runs, colors):
        times = np.arange(run['seconds'][0], end, step * CYCLE)
        rows = np.minimum(np.arange(len(times)) * step, len(run['angles']) - 1)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, times, run['angles'][rows], root)
        stream.log(f'{root}/points', rr.Points3D(np.array([run['tips'][0], runs[-1]['tips'][-1]]), radii=0.012, colors=(110, 115, 125), labels=['start', 'goal'], show_labels=True), static=True)
        for i, t in zip(rows, times):
            stream.set_time('time', duration=t)
            stream.log(f'{root}/path', rr.LineStrips3D([run['tips'][:i // STEP + 2]], colors=color, radii=0.004))
            if t >= 0:
                touched = run['gaps'][min(i // STEP, len(run['gaps']) - 1)] <= 0  # The box is red while the arm is inside.
                stream.log(f'{root}/box', rr.Boxes3D(sizes=[BOX_SIZE], centers=[center(speed, t)], colors=RED if touched else BLUE, fill_mode='solid'))
        for group, seconds, values in (('distance', run['seconds'][::STEP], run['gaps']), ('speed', run['seconds'], run['velocity'])):
            stream.log(f'{group}/{root}', rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
            stream.send_columns(f'{group}/{root}', indexes=[rr.TimeColumn('time', duration=seconds)], columns=rr.Scalars.columns(scalars=values))


if __name__ == '__main__':
    arguments = sys.argv[1:]
    output = Path(arguments.pop()) if arguments and arguments[-1].endswith('.rrd') else None
    directory = Path(arguments.pop()) if len(arguments) > 1 and arguments[-2] == '--csv' else None
    if directory:
        arguments.pop()
    if len(arguments) < 3 or (output and len(arguments) != 4):
        raise SystemExit(__doc__)
    model, speed, paths = Path(arguments[0]), float(arguments[1]), arguments[2:]
    if output and output.exists():
        raise SystemExit(f'Output exists: {output}')
    links = [surface(model / ASSETS / f'Link{i}.STL') for i in range(1, 7)]
    with ProcessPoolExecutor() as pool:
        runs = list(pool.map(trace, paths, repeat(links), repeat(speed)))
    for path, run in zip(paths, runs):
        show(path, run)
        if directory:
            with open(directory / f'arm-moving-{Path(path).name}', 'x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', *(f'joint{i}_rad' for i in range(1, 7)), 'box_y_m', 'distance_mm', 'max_joint_speed_rad_s', 'max_joint_acceleration_rad_s2'])
                for k, gap in enumerate(run['gaps']):
                    i = k * STEP
                    t = run['seconds'][i]
                    writer.writerow([f'{t:.3f}', *(f'{a:.5f}' for a in run['angles'][i]), f'{center(speed, max(t, 0))[1]:.4f}', f'{gap:.1f}', f"{run['velocity'][i]:.4f}", f"{run['acceleration'][i]:.3f}"])
    if output:
        import rerun as rr
        import rerun.blueprint as rrb

        with rr.RecordingStream('wmx3-r2-arm-moving') as stream:
            stream.save(output)
            record(stream, runs, speed, model)
            views = [rrb.Spatial3DView(origin=root, name=name, line_grid=rrb.LineGrid3D(spacing=0.1), eye_controls=eye())
                     for root, name in (('left', 'Where the box is now'), ('right', 'Where the box will be'))]
            stream.send_blueprint(rrb.Blueprint(
                rrb.Vertical(
                    rrb.Horizontal(*views),
                    rrb.Horizontal(
                        rrb.TimeSeriesView(origin='speed', name='Speed of the fastest joint [rad/s]'),
                        rrb.TimeSeriesView(origin='distance', name='Distance between the arm and the box [mm]')),
                    row_shares=[3, 2]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
