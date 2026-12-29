"""Show how the arm changed its destination, from CSV files of record_cycles and redirect_arm.py.

Usage: python redirect_to_rrd.py <CSV file> ...
       python redirect_to_rrd.py --csv <directory> <CSV file> ...
       python redirect_to_rrd.py <CSV "cancel"> <CSV "seamless"> <movensys-manipulator directory> <new RRD file>
The first form prints the speed and the acceleration. The second form also writes a small CSV file for each file.
The third form makes a Rerun recording.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from kinematics import flange

CYCLE = 0.001  # Seconds between two rows.
STILL = 300  # Cycles without motion that separate two moves.
PLACES = {'A': (0.33, 0.25, 0.25), 'B': (0.33, -0.30, 0.25), 'C': (0.42, -0.20, 0.12)}  # As in move_arm.py and redirect_arm.py.


def trace(path):
    """The move from A to C: joint angles, flange positions, speed [mm/s], and the strongest joint acceleration [rad/s^2] and jerk [rad/s^3]."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    moving = np.flatnonzero(np.abs(rows[:, 7:13]).max(axis=1) > 1e-6)
    move = np.split(moving, np.flatnonzero(np.diff(moving) > STILL) + 1)[1]  # The first one goes to A, the last one goes home.
    angles = rows[move[0] - 1:move[-1] + 2, 1:7]
    tips = np.array([flange(a)[0] for a in angles])
    speed = np.r_[0, np.linalg.norm(np.diff(tips, axis=0), axis=1)] / CYCLE * 1000
    acceleration, jerk = (np.abs(np.diff(angles, n=n, axis=0)).max(axis=1) / CYCLE**n for n in (2, 3))
    return {'angles': angles, 'tips': tips, 'speed': speed, 'acceleration': np.r_[0, acceleration, 0], 'jerk': jerk}


def show(path, run):
    still = int((run['speed'][2:-2] < 1e-3).sum())  # Cycles on the way without any motion.
    print(f"{Path(path).name}: A to C in {(len(run['speed']) - 2) * CYCLE:.2f} s, still for {still} ms on the way, "
          f"up to {run['acceleration'].max():.1f} rad/s^2 and {run['jerk'].max():.0f} rad/s^3, "
          f"{np.linalg.norm(run['tips'] - PLACES['B'], axis=1).min() * 1000:.1f} mm from B at the nearest, "
          f"ends {np.linalg.norm(run['tips'][-1] - PLACES['C']) * 1000:.3f} mm from C")


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(0.93, -0.42, 0.62), look_target=(0.24, 0.0, 0.215), eye_up=(0, 0, 1))


def record(stream, runs, model):
    import rerun as rr

    from model import log_arm

    colors = ((240, 120, 20), (30, 120, 240))
    length = max(len(run['speed']) for run in runs)
    for root, run, color in zip(('left', 'right'), runs, colors):
        rows = np.minimum(np.arange(0, length + 500, 20), len(run['speed']) - 1)
        times = np.arange(0, length + 500, 20) * CYCLE
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, times, run['angles'][rows], root)
        stream.log(f'{root}/places', rr.Points3D(list(PLACES.values()), labels=list(PLACES), colors=[(110, 115, 125), (110, 115, 125), (210, 40, 60)], radii=0.012), static=True)
        for i, t in zip(rows, times):
            stream.set_time('time', duration=t)
            stream.log(f'{root}/path', rr.LineStrips3D([run['tips'][:i + 1:10]], colors=color, radii=0.004))
    for quantity in ('speed', 'acceleration'):
        for name, run, color in zip(('stop, then a new goal', 'new goal on the way'), runs, colors):
            path = f"{quantity}/{name.replace(',', '').replace(' ', '_')}"
            stream.log(path, rr.SeriesLines(colors=color, names=name, widths=2), static=True)
            stream.send_columns(path, indexes=[rr.TimeColumn('time', duration=np.arange(len(run[quantity])) * CYCLE)], columns=rr.Scalars.columns(scalars=run[quantity]))


if __name__ == '__main__':
    arguments = sys.argv[1:]
    making = bool(arguments) and arguments[-1].endswith('.rrd')
    table = bool(arguments) and arguments[0] == '--csv'
    if not arguments or (making and len(arguments) != 4) or (table and len(arguments) < 3):
        raise SystemExit(__doc__)
    paths = arguments[:2] if making else arguments[2:] if table else arguments
    runs = [trace(path) for path in paths]
    for path, run in zip(paths, runs):
        show(path, run)
        if table:
            with open(Path(arguments[1]) / f'arm-redirect-{Path(path).name}', 'x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', 'x_mm', 'y_mm', 'z_mm', 'speed_mm_s', 'max_joint_acceleration_rad_s2'])
                for i, (tip, speed, acceleration) in enumerate(zip(run['tips'] * 1000, run['speed'], run['acceleration'])):
                    writer.writerow([f'{i * CYCLE:.3f}', *(f'{x:.2f}' for x in tip), f'{speed:.1f}', f'{acceleration:.2f}'])
    if making:
        import rerun as rr
        import rerun.blueprint as rrb

        output = Path(arguments[3])
        if output.exists():
            raise SystemExit(f'Output exists: {output}')
        with rr.RecordingStream('wmx3-r2-arm-redirect') as stream:
            stream.save(output)
            record(stream, runs, Path(arguments[2]))
            grid = rrb.LineGrid3D(spacing=0.1)
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Vertical(
                        rrb.Spatial3DView(origin='left', name='Stop, then a new goal (WMX R2)', line_grid=grid, eye_controls=eye()),
                        rrb.Spatial3DView(origin='right', name='New goal on the way (added node)', line_grid=grid, eye_controls=eye())),
                    rrb.Vertical(
                        rrb.TimeSeriesView(origin='speed', name='Flange speed [mm/s]', plot_legend=rrb.Corner2D.RightTop),
                        rrb.TimeSeriesView(origin='acceleration', name='Strongest joint acceleration [rad/s2]', plot_legend=rrb.PlotLegend(visible=False)))),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
