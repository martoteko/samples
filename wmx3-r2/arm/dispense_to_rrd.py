"""Show where the output of dispense_sphere.py switched, from CSV files of record_cycles.

Usage: python dispense_to_rrd.py <CSV file> ...
       python dispense_to_rrd.py --csv <new CSV file> <CSV file> ...
       python dispense_to_rrd.py <CSV "clock", busy> <CSV "engine", busy> <movensys-manipulator directory> <new RRD file>
The first form prints how far from their places the switches were. The second form also writes a table of them.
The third form makes a Rerun recording.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from dispense_plan import crossings
from sphere import CENTER, RADIUS, tool

CYCLE = 0.001  # Seconds between two rows.
STILL = 300  # Cycles without motion that separate two moves.
PIECE = 8  # Cycles in one piece of the drawn line.


def trace(path):
    """The longest move in the file, and for each place where the output should switch: how far away it switched [mm]."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    moving = np.flatnonzero(np.abs(rows[:, 7:13]).max(axis=1) > 1e-6)
    move = max(np.split(moving, np.flatnonzero(np.diff(moving) > STILL) + 1), key=len)
    part = slice(move[0], move[-1] + 1)
    angles, output = rows[part, 1:7], rows[part, 13].astype(int) & 1
    tips = np.array([tool(a)[0] for a in angles])
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tips, axis=0), axis=1))] * 1000
    cycles = np.arange(len(length))
    places = crossings(tips - CENTER)
    switched = np.flatnonzero(np.diff(output)) + 1
    if [bool(output[i]) for i in switched] != [on for _, on in places]:
        raise SystemExit(f'{path}: the switches do not match the plan')
    errors = [np.interp(i, cycles, length) - np.interp(place, cycles, length) for i, (place, _) in zip(switched, places)]
    return {'angles': angles, 'tips': tips, 'output': output, 'errors': np.array(errors), 'switched': switched, 'places': places}


def show(path, run):
    e = run['errors']
    print(f"{Path(path).name}: {len(e)} switches, {e.min():+.2f} to {e.max():+.2f} mm from their places (+: late), median {np.median(e):+.2f} mm")


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(0.52, -0.31, 0.44), look_target=(0.335, -0.05, 0.215), eye_up=(0, 0, 1))


def views(root, name):
    """The arm, and the line on the sphere from above without the arm."""
    import rerun.blueprint as rrb
    above = rrb.EyeControls3D(position=(CENTER[0], CENTER[1], CENTER[2] + 0.24), look_target=CENTER, eye_up=(0, 1, 0))
    grid = rrb.LineGrid3D(visible=False)
    return (rrb.Spatial3DView(origin=root, name=name, line_grid=grid, eye_controls=eye()),
            rrb.Spatial3DView(origin=root, name=f'{name}, from above', line_grid=grid, eye_controls=above,
                              contents=[f'/{root}/sphere', f'/{root}/plan', f'/{root}/dispensed/**']))


def record(stream, runs, model):
    import rerun as rr

    from kinematics import flange
    from model import log_arm

    turns = np.radians(np.arange(0, 360, 60))
    tilts = np.radians(np.linspace(8, 48, 30))
    for root, run, color in zip(('left', 'right'), runs, ((240, 120, 20), (30, 120, 240))):
        rows = np.arange(0, len(run['output']), 20)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, rows * CYCLE, run['angles'][rows], root)
        stream.log(f'{root}/sphere', rr.Ellipsoids3D(centers=[CENTER], half_sizes=[[RADIUS - 0.0005] * 3], colors=(225, 228, 232), fill_mode='solid'), static=True)
        stream.log(f'{root}/stand', rr.Boxes3D(centers=[[*CENTER[:2], (CENTER[2] - RADIUS) / 2]], sizes=[[0.05, 0.05, CENTER[2] - RADIUS + 0.01]], colors=(110, 115, 125), fill_mode='solid'), static=True)
        # The six places where the output should switch, as lines down the sphere.
        stream.log(f'{root}/plan', rr.LineStrips3D(
            [CENTER + (RADIUS + 0.0004) * np.c_[np.sin(tilts) * np.cos(a), np.sin(tilts) * np.sin(a), np.cos(tilts)] for a in turns],
            colors=(90, 95, 105), radii=0.0007), static=True)
        outward = run['tips'] + (run['tips'] - CENTER) / RADIUS * 0.001
        on = run['output'][:-PIECE:PIECE] == 1
        points = outward[::PIECE]
        # Every section with the output on is one line of its own, so only the newest one has to be logged again.
        edges = np.flatnonzero(np.diff(np.r_[False, on, False]))
        sections = list(zip(edges[::2], edges[1::2]))
        for i in rows:
            stream.set_time('time', duration=i * CYCLE)
            stream.log(f'{root}/tool', rr.LineStrips3D([[flange(run['angles'][i])[0], run['tips'][i]]], colors=color if run['output'][i] else (60, 65, 75), radii=0.004))
            if i % 80 == 0 or i == rows[-1]:
                for n, (first, last) in enumerate(sections):
                    if first < i // PIECE and i // PIECE < last + 80 // PIECE + 1:
                        stream.log(f'{root}/dispensed/{n}', rr.LineStrips3D([points[first:min(last, i // PIECE) + 1]], colors=color, radii=0.0024))
    for name, run, color in zip(('from ROS 2', 'in the engine'), runs, ((240, 120, 20), (30, 120, 240))):
        path = f"error/{name.replace(' ', '_')}"
        stream.log(path, rr.SeriesPoints(colors=color, names=name, marker_sizes=4), static=True)
        for i, error in zip(run['switched'], run['errors']):
            stream.set_time('time', duration=i * CYCLE)
            stream.log(path, rr.Scalars(error))
        path = f"output/{name.replace(' ', '_')}"
        stream.log(path, rr.SeriesLines(colors=color, names=name, widths=2), static=True)
        stream.send_columns(path, indexes=[rr.TimeColumn('time', duration=np.arange(len(run['output'])) * CYCLE)], columns=rr.Scalars.columns(scalars=run['output'].astype(float)))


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
        with open(arguments[1], 'x', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['run', 'switch', 'on', 'place_s', 'switched_s', 'error_mm'])
            for path, run in zip(paths, runs):
                for n, (i, (place, on), error) in enumerate(zip(run['switched'], run['places'], run['errors']), 1):
                    writer.writerow([Path(path).stem, n, int(on), f'{place * CYCLE:.4f}', f'{i * CYCLE:.3f}', f'{error:.3f}'])
    if making:
        import rerun as rr
        import rerun.blueprint as rrb

        output = Path(arguments[3])
        if output.exists():
            raise SystemExit(f'Output exists: {output}')
        with rr.RecordingStream('wmx3-r2-arm-dispense') as stream:
            stream.save(output)
            record(stream, runs, Path(arguments[2]))
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Grid(*views('left', 'From ROS 2'), *views('right', 'In the engine'), grid_columns=2),
                    rrb.Vertical(
                        rrb.TimeSeriesView(origin='error', name='Distance from the right place [mm] (+: late)', plot_legend=rrb.Corner2D.RightTop),
                        rrb.TimeSeriesView(origin='output', name='Output (1: on)', plot_legend=rrb.PlotLegend(visible=False))),
                    column_shares=[3, 2]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
