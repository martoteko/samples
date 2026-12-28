"""Show how the tool follows the sphere, from CSV files of record_cycles and trace_sphere.py.

Usage: python sphere_to_rrd.py <CSV file> ...
       python sphere_to_rrd.py <CSV "down"> <CSV "normal"> <CSV "normal" with few points> <movensys-manipulator directory> <new RRD file>
The first form prints the largest errors on the spiral. The second form also makes a Rerun recording.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from kinematics import flange
from sphere import CENTER, RADIUS, RAMP, tool

CYCLE = 0.001  # Seconds between two rows.
MARGIN = 500  # Cycles to show before and after the spiral.


def trace(path):
    """The longest move in the file: joint angles, and the gap to the sphere, speed, and tilt of the tool in each cycle."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    moving = np.r_[False, np.abs(rows[:, 7:13]).max(axis=1) > 0, False]
    edges = np.flatnonzero(np.diff(moving))
    begin, end = max(zip(edges[::2], edges[1::2]), key=lambda move: move[1] - move[0])
    part = slice(begin - MARGIN, end + MARGIN)
    angles, joint_speed = rows[part, 1:7], rows[part, 7:13]
    tips, directions = (np.array(values) for values in zip(*(tool(a) for a in angles)))
    away = np.linalg.norm(tips - CENTER, axis=1)
    normals = (tips - CENTER) / away[:, None]
    return {
        'angles': angles, 'tips': tips, 'normals': normals,
        'gap': (away - RADIUS) * 1000,  # [mm] Negative: inside the sphere.
        'speed': np.linalg.norm(np.gradient(tips, CYCLE, axis=0), axis=1) * 1000,  # [mm/s]
        'tilt': np.degrees(np.arctan2(np.linalg.norm(np.cross(directions, normals), axis=1), -(directions * normals).sum(axis=1))),
        'joint speed': joint_speed, 'joint acceleration': np.diff(joint_speed, axis=0, prepend=0) / CYCLE,
    }


def show(path, run):
    on = slice(MARGIN, -MARGIN)
    steady = slice(MARGIN + round(RAMP / CYCLE), -MARGIN - round(RAMP / CYCLE))
    gap, speed, tilt = run['gap'][on], run['speed'][steady], run['tilt'][on]
    print(f"{Path(path).name}: gap {gap.min():.4f} to {gap.max():.4f} mm, speed {speed.min():.2f} to {speed.max():.2f} mm/s, "
          f"tilt from the normal up to {tilt.max():.3f} deg, joints up to {np.abs(run['joint speed'][on]).max():.2f} rad/s "
          f"and {np.abs(run['joint acceleration'][on]).max():.2f} rad/s^2")


def record(stream, runs, model, plots=True):
    import rerun as rr

    from model import log_arm

    down, normal, few = runs
    colors = {'vertical tool': (240, 120, 20), 'along the normal': (30, 120, 240), 'along the normal, few points': (150, 90, 190)}
    for root, run, color in (('left', down, colors['vertical tool']), ('right', normal, colors['along the normal'])):
        rows = np.arange(0, len(run['gap']), 20)
        seconds = (rows - MARGIN) * CYCLE
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, seconds, run['angles'][rows], root)
        stream.log(f'{root}/sphere', rr.Ellipsoids3D(centers=[CENTER], half_sizes=[[RADIUS - 0.0005] * 3], colors=(120, 190, 170), fill_mode='solid'), static=True)
        stream.log(f'{root}/stand', rr.Boxes3D(centers=[[*CENTER[:2], (CENTER[2] - RADIUS) / 2]], sizes=[[0.05, 0.05, CENTER[2] - RADIUS + 0.01]], colors=(110, 115, 125), fill_mode='solid'), static=True)
        for i, t in zip(rows, seconds):
            stream.set_time('time', duration=t)
            position = flange(run['angles'][i])[0]
            tip, out = run['tips'][i], run['normals'][i]
            stream.log(f'{root}/tool', rr.LineStrips3D([[position, tip]], colors=(60, 65, 75), radii=0.004))
            stream.log(f'{root}/normal', rr.Arrows3D(origins=[tip], vectors=[out * 0.11], colors=(220, 50, 60), radii=0.002))
            if i % 80 == 0 or i == rows[-1]:
                stream.log(f'{root}/path', rr.LineStrips3D([(run['tips'] + run['normals'] * 0.001)[MARGIN:max(i, MARGIN) + 1:20]], colors=color, radii=0.0018))
    if not plots:
        return
    for (name, color), run in zip(colors.items(), (down, normal, few)):
        time = rr.TimeColumn('time', duration=((np.arange(len(run['gap'])) - MARGIN) * CYCLE)[::4])
        for plot in ('gap', 'speed', 'tilt'):
            path = f"{plot}/{name.replace(',', '').replace(' ', '_')}"
            stream.log(path, rr.SeriesLines(colors=color, names=name, widths=2), static=True)
            stream.send_columns(path, indexes=[time], columns=rr.Scalars.columns(scalars=run[plot][::4]))


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(0.88, 0.40, 0.62), look_target=(0.24, -0.05, 0.27), eye_up=(0, 0, 1))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    making = sys.argv[-1].endswith('.rrd')
    if making and len(sys.argv) != 6:
        raise SystemExit(__doc__)
    paths = sys.argv[1:4] if making else sys.argv[1:]
    runs = []
    for path in paths:
        runs.append(trace(path))
        show(path, runs[-1])
    if making:
        import rerun as rr
        import rerun.blueprint as rrb

        output = Path(sys.argv[5])
        if output.exists():
            raise SystemExit(f'Output exists: {output}')
        with rr.RecordingStream('wmx3-r2-arm-sphere') as stream:
            stream.save(output)
            record(stream, runs, Path(sys.argv[4]))
            grid = rrb.LineGrid3D(spacing=0.1)
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Vertical(
                        rrb.Spatial3DView(origin='left', name='Vertical tool', line_grid=grid, eye_controls=eye()),
                        rrb.Spatial3DView(origin='right', name='Tool along the normal (red)', line_grid=grid, eye_controls=eye())),
                    rrb.Vertical(
                        rrb.TimeSeriesView(origin='gap', name='Gap between the tool and the sphere [mm]', plot_legend=rrb.PlotLegend(visible=False)),
                        rrb.TimeSeriesView(origin='speed', name='Tool speed [mm/s]', plot_legend=rrb.PlotLegend(visible=False)),
                        rrb.TimeSeriesView(origin='tilt', name='Tilt of the tool from the normal [deg]', plot_legend=rrb.Corner2D.LeftTop)),
                    column_shares=[1, 1]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
