"""Show how the arm went around the box that appeared on the way, from CSV files of record_cycles and dodge_box.py.

Usage: python dodge_to_rrd.py <movensys-manipulator directory> <seconds until the box> <CSV file> ...
       python dodge_to_rrd.py <movensys-manipulator directory> <seconds until the box> <CSV "stop"> <CSV "flow"> <new RRD file>
       python dodge_to_rrd.py <movensys-manipulator directory> <seconds until the box> <CSV file> ... --csv <directory>
The first form prints the values. The second form also makes a Rerun recording, and the third one a small CSV file for each file.
The time is 0 when the box appears.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from box_to_rrd import BOX_CENTER, BOX_SIZE, distance, surface
from kinematics import flange
from model import ASSETS, log_arm

CYCLE = 0.001  # Seconds between two rows.
STILL = 900  # Cycles without motion that separate two moves.
STEP = 10  # Cycles between two values of the distance.
ORANGE, GREEN, RED, BLUE = (240, 120, 20), (40, 160, 80), (220, 40, 40), (120, 150, 200)


def trace(path, links, delay):
    """The last move in the file, which is the one with the box."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    moving = np.flatnonzero(np.abs(rows[:, 7:13]).max(axis=1) > 1e-6)
    move = np.split(moving, np.flatnonzero(np.diff(moving) > STILL) + 1)[-1]
    angles = rows[move[0] - 1:move[-1] + 2, 1:7]
    velocity, acceleration, jerk = (np.abs(np.diff(angles, n=n, axis=0)).max(axis=1) / CYCLE**n for n in (1, 2, 3))
    gaps = np.array([distance(links, a) for a in angles[::STEP]])
    box = round(delay / CYCLE)
    return {'seconds': np.arange(len(angles)) * CYCLE - delay, 'angles': angles, 'velocity': np.r_[0, velocity], 'acceleration': np.r_[0, acceleration, 0],
            'jerk': jerk, 'gaps': gaps, 'box': box, 'still': int((velocity[2:-2] < 1e-5).sum()), 'tips': np.array([flange(a)[0] for a in angles[::STEP]])}


def show(path, run):
    after = run['gaps'][run['box'] // STEP:]
    print(f"{Path(path).name}: box at {after[0]:.0f} mm from the arm, {run['seconds'][-1]:.2f} s to the goal, still for {run['still']} ms, "
          f"nearest {after.min():.1f} mm, up to {run['velocity'].max():.2f} rad/s, {run['acceleration'].max():.1f} rad/s^2, {run['jerk'].max():.0f} rad/s^3")


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(1.12, 0.62, 0.8), look_target=(0.1, 0.05, 0.22), eye_up=(0, 0, 1))


def record(stream, runs, model):
    import rerun as rr

    end = max(run['seconds'][-1] for run in runs) + 0.5
    names = 'stop and plan', 'plan on the way'
    for root, name, run, color in zip(('left', 'right'), names, runs, (ORANGE, GREEN)):
        times = np.arange(run['seconds'][0], end, 0.02)
        rows = np.minimum(np.arange(len(times)) * 20, len(run['angles']) - 1)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, times, run['angles'][rows], root)
        stream.log(f'{root}/points', rr.Points3D(run['tips'][[0, -1]], radii=0.012, colors=(110, 115, 125), labels=['start', 'goal'], show_labels=True), static=True)
        for i, t in zip(rows, times):
            stream.set_time('time', duration=t)
            stream.log(f'{root}/path', rr.LineStrips3D([run['tips'][:i // STEP + 2]], colors=color, radii=0.004))
        stream.set_time('time', duration=0)
        stream.log(f'{root}/box', rr.Boxes3D(sizes=[BOX_SIZE], centers=[BOX_CENTER], colors=RED if run['gaps'][run['box'] // STEP:].min() <= 0 else BLUE, fill_mode='solid'))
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
    model, delay, paths = Path(arguments[0]), float(arguments[1]), arguments[2:]
    if output and output.exists():
        raise SystemExit(f'Output exists: {output}')
    links = [surface(model / ASSETS / f'Link{i}.STL') for i in range(1, 7)]
    runs = [trace(path, links, delay) for path in paths]
    for path, run in zip(paths, runs):
        show(path, run)
        if directory:
            with open(directory / f'arm-dodge-{Path(path).name}', 'x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', *(f'joint{i}_rad' for i in range(1, 7)), 'distance_mm', 'max_joint_speed_rad_s', 'max_joint_acceleration_rad_s2'])
                for k, gap in enumerate(run['gaps']):
                    i = k * STEP
                    writer.writerow([f"{run['seconds'][i]:.3f}", *(f'{a:.5f}' for a in run['angles'][i]), f'{gap:.1f}', f"{run['velocity'][i]:.4f}", f"{run['acceleration'][i]:.3f}"])
    if output:
        import rerun as rr
        import rerun.blueprint as rrb

        with rr.RecordingStream('wmx3-r2-arm-dodge') as stream:
            stream.save(output)
            record(stream, runs, model)
            views = [rrb.Spatial3DView(origin=root, name=name, line_grid=rrb.LineGrid3D(spacing=0.1), eye_controls=eye())
                     for root, name in (('left', 'Stop, then plan'), ('right', 'Plan on the way'))]
            stream.send_blueprint(rrb.Blueprint(
                rrb.Vertical(
                    rrb.Horizontal(*views),
                    rrb.Horizontal(
                        rrb.TimeSeriesView(origin='speed', name='Speed of the fastest joint [rad/s]'),
                        rrb.TimeSeriesView(origin='distance', name='Distance between the arm and the box [mm]')),
                    row_shares=[3, 2]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
