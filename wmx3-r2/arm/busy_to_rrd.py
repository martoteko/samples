"""Compare the two ways of busy_sphere.py, from CSV files of record_cycles.

Usage: python busy_to_rrd.py <CSV file> ...
       python busy_to_rrd.py --csv <CSV file> <new CSV file>
       python busy_to_rrd.py <CSV "stream", busy> <CSV "trajectory", busy> <CSV "stream", not busy> <movensys-manipulator directory> <new RRD file>
The first form prints the errors on the spiral. The second form also writes the gap and the speed in each cycle.
The third form makes a Rerun recording.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from sphere import CENTER, RADIUS, RAMP, tool
from sphere_to_rrd import CYCLE

SPEED = 40  # [mm/s] The speed that busy_sphere.py asks for.
TOLERANCE = 4  # [mm/s] 10 % of it.
PIECE = 16  # Cycles in one piece of the colored line.
STILL = 300  # Cycles without motion that separate two moves.


def trace(path):
    """The longest move in the file: joint angles, and the gap to the sphere and the speed of the tool in each cycle."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    moving = np.flatnonzero(np.abs(rows[:, 7:13]).max(axis=1) > 1e-6)
    move = max(np.split(moving, np.flatnonzero(np.diff(moving) > STILL) + 1), key=len)
    angles = rows[move[0]:move[-1] + 1, 1:7]
    tips = np.array([tool(a)[0] for a in angles])
    return {'angles': angles, 'tips': tips,
            'gap': (np.linalg.norm(tips - CENTER, axis=1) - RADIUS) * 1000,  # [mm] Negative: inside the sphere.
            'speed': np.linalg.norm(np.gradient(tips, CYCLE, axis=0), axis=1) * 1000}  # [mm/s]


def show(path, run):
    skip = round(RAMP / CYCLE) + 200
    speed = run['speed'][skip:-skip]
    print(f"{Path(path).name}: gap {run['gap'].min():.3f} to {run['gap'].max():.3f} mm, speed {speed.min():.1f} to {speed.max():.1f} mm/s, "
          f"{TOLERANCE} mm/s or more away from {SPEED} mm/s for {np.mean(np.abs(speed - SPEED) >= TOLERANCE) * 100:.1f} % of the time")


def record(stream, runs, model):
    import rerun as rr

    from kinematics import flange
    from model import log_arm

    busy, once, _ = runs
    for root, run in (('left', busy), ('right', once)):
        rows = np.arange(0, len(run['gap']), 20)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, rows * CYCLE, run['angles'][rows], root)
        stream.log(f'{root}/sphere', rr.Ellipsoids3D(centers=[CENTER], half_sizes=[[RADIUS - 0.0005] * 3], colors=(225, 228, 232), fill_mode='solid'), static=True)
        stream.log(f'{root}/stand', rr.Boxes3D(centers=[[*CENTER[:2], (CENTER[2] - RADIUS) / 2]], sizes=[[0.05, 0.05, CENTER[2] - RADIUS + 0.01]], colors=(110, 115, 125), fill_mode='solid'), static=True)
        off = np.clip(np.abs(run['speed'] - SPEED) / 15, 0, 1)[:, None]
        colors = ((1 - off) * [30, 120, 240] + off * [235, 60, 30]).astype(np.uint8)
        outward = run['tips'] + (run['tips'] - CENTER) / RADIUS * 0.001
        for i in rows:
            stream.set_time('time', duration=i * CYCLE)
            stream.log(f'{root}/tool', rr.LineStrips3D([[flange(run['angles'][i])[0], run['tips'][i]]], colors=(60, 65, 75), radii=0.004))
            if i % 80 == 0 or i == rows[-1]:
                path = outward[:i + 1:PIECE]
                stream.log(f'{root}/path', rr.LineStrips3D(np.stack([path[:-1], path[1:]], axis=1), colors=colors[:i + 1:PIECE][:-1], radii=0.0022))
    for name, color, run in zip(('targets one by one, busy', 'whole trajectory, busy', 'targets one by one, not busy'), ((240, 120, 20), (30, 120, 240), (150, 155, 165)), runs):
        for plot in ('gap', 'speed'):
            path = f"{plot}/{name.replace(',', '').replace(' ', '_')}"
            stream.log(path, rr.SeriesLines(colors=color, names=name, widths=1.5), static=True)
            stream.send_columns(path, indexes=[rr.TimeColumn('time', duration=np.arange(len(run[plot])) * CYCLE)], columns=rr.Scalars.columns(scalars=run[plot]))


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(0.66, -0.42, 0.50), look_target=(0.29, -0.05, 0.27), eye_up=(0, 0, 1))


if __name__ == '__main__':
    arguments = sys.argv[1:]
    if not arguments or (arguments[0] == '--csv' and len(arguments) != 3) or (arguments[-1].endswith('.rrd') and len(arguments) != 5):
        raise SystemExit(__doc__)
    if arguments[0] == '--csv':
        run = trace(arguments[1])
        show(arguments[1], run)
        with open(arguments[2], 'x', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['seconds', 'gap_mm', 'speed_mm_s'])
            for i, (gap, speed) in enumerate(zip(run['gap'], run['speed'])):
                writer.writerow([f'{i * CYCLE:.3f}', f'{gap:.4f}', f'{speed:.3f}'])
        raise SystemExit
    making = arguments[-1].endswith('.rrd')
    paths = arguments[:3] if making else arguments
    runs = [trace(path) for path in paths]
    for path, run in zip(paths, runs):
        show(path, run)
    if making:
        import rerun as rr
        import rerun.blueprint as rrb

        output = Path(arguments[4])
        if output.exists():
            raise SystemExit(f'Output exists: {output}')
        with rr.RecordingStream('wmx3-r2-arm-busy') as stream:
            stream.save(output)
            record(stream, runs, Path(arguments[3]))
            grid = rrb.LineGrid3D(spacing=0.1)
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Vertical(
                        rrb.Spatial3DView(origin='left', name='Targets one by one, busy computer', line_grid=grid, eye_controls=eye()),
                        rrb.Spatial3DView(origin='right', name='Whole trajectory, busy computer', line_grid=grid, eye_controls=eye())),
                    rrb.Vertical(
                        rrb.TimeSeriesView(origin='speed', name='Tool speed [mm/s]', plot_legend=rrb.Corner2D.RightBottom),
                        rrb.TimeSeriesView(origin='gap', name='Gap between the tool and the sphere [mm]', plot_legend=rrb.PlotLegend(visible=False)))),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
