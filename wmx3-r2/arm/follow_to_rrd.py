"""Show how well the tool follows a sphere that is not where it should be, from CSV files of record_cycles and follow_sphere.py.

Usage: python follow_to_rrd.py [--csv <directory>] <CSV file> ...
       python follow_to_rrd.py <CSV "plain"> <CSV "correct"> <movensys-manipulator directory> <new RRD file>
The first form prints the largest errors on the spiral, and with --csv writes arm-follow-<name>.csv, one row for each cycle.
The second form also makes a Rerun recording. The sphere is 1 mm further along x than sphere.py says, as in distance_sensor.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from kinematics import flange
from sphere import CENTER, RADIUS, RAMP, TOOL, spiral

CYCLE = 0.001  # Seconds between two rows.
REAL = CENTER + np.array([0.001, 0, 0])
BEFORE = 2.0  # Seconds from the start of the goal of follow_sphere.py to the start of the spiral.
MARGIN = 90  # Cycles to show before and after the spiral. The correction ends 100 cycles after it.


def place(angles):
    position, orientation, _ = flange(angles)
    return position + TOOL * orientation[:, 2], orientation[:, 2]


def trace(path):
    """The spiral: joint angles, and gap, speed and tilt of the tool in each cycle."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row[:13]] for row in list(csv.reader(f))[1:]])
    moving = np.abs(rows[:, 7:13]).max(axis=1) > 0
    # The goal starts after a rest, 20 mm above the place where the sphere should be.
    starts = [i for i in np.flatnonzero(np.diff(moving.astype(int)) == 1) if i > 100 and not moving[i - 100:i].any()
              and abs(np.linalg.norm(place(rows[i, 1:7])[0] - CENTER) - RADIUS - 0.02) < 1e-4]
    count = round(spiral(0.04)[1] / CYCLE)
    begin = starts[0] + round(BEFORE / CYCLE)
    part = slice(begin - MARGIN, begin + count + MARGIN)
    angles = rows[part, 1:7]
    tips, directions = (np.array(values) for values in zip(*(place(a) for a in angles)))
    away = np.linalg.norm(tips - REAL, axis=1)
    normals = (tips - REAL) / away[:, None]
    velocity = np.diff(angles, axis=0, prepend=angles[:1]) / CYCLE
    return {
        'time': (np.arange(len(tips)) - MARGIN) * CYCLE, 'angles': angles, 'tips': tips, 'normals': normals,
        'gap': (away - RADIUS) * 1000,  # [mm] Negative: inside the sphere.
        'speed': np.linalg.norm(np.gradient(tips, CYCLE, axis=0), axis=1) * 1000,  # [mm/s]
        'tilt': np.degrees(np.arctan2(np.linalg.norm(np.cross(directions, normals), axis=1), -(directions * normals).sum(axis=1))),
        'acceleration': np.abs(np.diff(velocity, axis=0, prepend=velocity[:1])).max(axis=1) / CYCLE,
    }


def show(path, run):
    on = slice(MARGIN, -MARGIN)
    steady = slice(MARGIN + round(RAMP / CYCLE), -MARGIN - round(RAMP / CYCLE))
    gap, speed = run['gap'][on], run['speed'][steady]
    print(f"{Path(path).name}: gap {gap.min():.4f} to {gap.max():.4f} mm, root mean square {np.sqrt((gap ** 2).mean()):.4f} mm, "
          f"speed {speed.min():.2f} to {speed.max():.2f} mm/s, tilt up to {run['tilt'][on].max():.3f} deg, joints up to {run['acceleration'][on][5:].max():.2f} rad/s^2")


GOOD = 0.05  # A gap up to this is drawn in green [mm].
COLORS = {'plain': (240, 120, 20), 'correct': (30, 120, 240)}


def trail(gap):
    """Red inside the sphere, yellow above it, green on it."""
    return [(40, 170, 90) if abs(g) <= GOOD else (210, 40, 50) if g < 0 else (240, 180, 0) for g in gap]


def record(stream, runs, model):
    import rerun as rr

    from model import log_arm

    for root, run in runs.items():
        rows = np.arange(0, len(run['gap']), 20)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, run['time'][rows], run['angles'][rows], root)
        stream.log(f'{root}/sphere', rr.Ellipsoids3D(centers=[REAL], half_sizes=[[RADIUS - 0.0005] * 3], colors=(150, 160, 175), fill_mode='solid'), static=True)
        stream.log(f'{root}/stand', rr.Boxes3D(centers=[[*REAL[:2], (REAL[2] - RADIUS) / 2]], sizes=[[0.05, 0.05, REAL[2] - RADIUS + 0.01]], colors=(110, 115, 125), fill_mode='solid'), static=True)
        points = (run['tips'] + run['normals'] * 0.0015)[MARGIN:-MARGIN:40]
        strips, colors = np.stack([points[:-1], points[1:]], axis=1), trail(run['gap'][MARGIN:-MARGIN:40])
        for i in rows:
            stream.set_time('time', duration=run['time'][i])
            stream.log(f'{root}/tool', rr.LineStrips3D([[flange(run['angles'][i])[0], run['tips'][i]]], colors=(60, 65, 75), radii=0.004))
            done = np.clip((i - MARGIN) // 40, 0, len(strips))
            if done and i % 80 == 20:
                stream.log(f'{root}/path', rr.LineStrips3D(strips[:done], colors=colors[:done], radii=0.0022))
        for plot in ('gap', 'speed'):
            stream.log(f'{plot}/{root}', rr.SeriesLines(colors=COLORS[root], names=root, widths=2), static=True)
            stream.send_columns(f'{plot}/{root}', indexes=[rr.TimeColumn('time', duration=run['time'][::4])], columns=rr.Scalars.columns(scalars=run[plot][::4]))


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(0.70, 0.27, 0.43), look_target=(0.29, -0.05, 0.255), eye_up=(0, 0, 1))


if __name__ == '__main__':
    arguments, folder = sys.argv[1:], None
    if arguments[:1] == ['--csv']:
        folder, arguments = Path(arguments[1]), arguments[2:]
    making = arguments[-1:] and arguments[-1].endswith('.rrd')
    if not arguments or making and (folder or len(arguments) != 4):
        raise SystemExit(__doc__)
    runs = []
    for path in arguments[:2] if making else arguments:
        run = trace(path)
        show(path, run)
        runs.append(run)
        if folder:
            with open(folder / f'arm-follow-{Path(path).stem}.csv', 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', 'x_mm', 'y_mm', 'z_mm', 'gap_mm', 'speed_mm_s', 'tilt_deg', 'max_joint_acceleration_rad_s2'])
                for i in range(MARGIN, len(run['time']) - MARGIN):
                    writer.writerow([f"{run['time'][i]:.3f}", *(f'{x * 1000:.3f}' for x in run['tips'][i]),
                                     f"{run['gap'][i]:.4f}", f"{run['speed'][i]:.2f}", f"{run['tilt'][i]:.3f}", f"{run['acceleration'][i]:.2f}"])
    if making:
        import rerun as rr
        import rerun.blueprint as rrb

        output = Path(arguments[3])
        if output.exists():
            raise SystemExit(f'Output exists: {output}')
        with rr.RecordingStream('wmx3-r2-arm-follow') as stream:
            stream.save(output)
            record(stream, dict(zip(COLORS, runs)), Path(arguments[2]))
            grid = rrb.LineGrid3D(spacing=0.1)
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Vertical(
                        rrb.Spatial3DView(origin='plain', name='Without the sensor', line_grid=grid, eye_controls=eye()),
                        rrb.Spatial3DView(origin='correct', name='Corrected with the sensor', line_grid=grid, eye_controls=eye())),
                    rrb.Vertical(
                        rrb.TimeSeriesView(origin='gap', name='Gap between the tool and the sphere [mm]', plot_legend=rrb.Corner2D.RightTop),
                        rrb.TimeSeriesView(origin='speed', name='Tool speed [mm/s]', plot_legend=rrb.PlotLegend(visible=False))),
                    column_shares=[1, 1]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
