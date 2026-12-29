"""Show how well the tool follows a sphere with smooth bumps, from CSV files of record_cycles and bumpy_sphere.py.

Usage: python bumpy_to_rrd.py [--csv <directory>] <speed in mm/s> <CSV file> ...
       python bumpy_to_rrd.py <CSV "sensor" below> <CSV "sensor" ahead> <movensys-manipulator directory> <new RRD file>
The first form prints the largest errors, without the first and the last second of the spiral, in which the speed changes,
and with --csv writes arm-bumpy-<name>.csv, one row for each cycle. The second form makes a Rerun recording of runs with 40 mm/s.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from bumps import gap, surface
from kinematics import flange
from sphere import CENTER, RADIUS, TOOL

CYCLE = 0.001  # Seconds between two rows.


def trace(path, speed):
    """The spiral without its first and last second: joint angles, and gap, speed and tilt of the tool in each cycle."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row[:13]] for row in list(csv.reader(f))[1:]])
    moving = np.abs(rows[:, 7:13]).max(axis=1) > 0

    def place(angles):
        position, orientation, _ = flange(angles)
        return position + TOOL * orientation[:, 2], orientation[:, 2]

    # The goal starts after a rest, 20 mm above the surface. The spiral starts 2 s later.
    starts = [i for i in np.flatnonzero(np.diff(moving.astype(int)) == 1) if i > 100 and not moving[i - 100:i].any()
              and 0.015 < np.linalg.norm(place(rows[i, 1:7])[0] - CENTER) - RADIUS < 0.025]
    angles = rows[starts[0] + 3000:, 1:7]
    tips, directions = (np.array(values) for values in zip(*(place(a) for a in angles)))
    speeds = np.linalg.norm(np.gradient(tips, CYCLE, axis=0), axis=1) * 1000  # [mm/s]
    end = np.flatnonzero(speeds > 0.9 * speed)
    end = end[np.flatnonzero(np.diff(end, append=10**9) > 100)[0]] - 200  # The first time that the tool slows down.
    part = slice(0, end)
    distance, normals = gap(tips[part])
    velocity = np.diff(angles, axis=0) / CYCLE
    return {
        'time': np.arange(end) * CYCLE + 1, 'angles': angles[part], 'tips': tips[part], 'normals': normals, 'gap': distance * 1000, 'speed': speeds[part],
        'tilt': np.degrees(np.arccos(np.clip(-(directions[part] * normals).sum(axis=1), -1, 1))),
        'acceleration': np.abs(np.diff(velocity, axis=0)).max(axis=1)[part] / CYCLE,
    }


def show(path, run):
    print(f"{Path(path).name}: {run['time'][-1] - 1:.1f} s, gap {run['gap'].min():.4f} to {run['gap'].max():.4f} mm, "
          f"root mean square {np.sqrt((run['gap'] ** 2).mean()):.4f} mm, speed {run['speed'].min():.1f} to {run['speed'].max():.1f} mm/s, "
          f"tilt up to {run['tilt'].max():.1f} deg, joints up to {run['acceleration'].max():.1f} rad/s^2")


GOOD = 0.05  # A gap up to this is drawn in green [mm].
NAMES = {'below': ('Sensor at the tool', (240, 120, 20)), 'ahead': ('Sensor 3 mm ahead', (30, 120, 240))}


def mesh():
    """The bumpy sphere: vertices, triangles and normals."""
    tilt, turn = np.meshgrid(np.linspace(0, np.pi, 181), np.linspace(0, 2 * np.pi, 361), indexing='ij')
    out = np.stack([np.sin(tilt) * np.cos(turn), np.sin(tilt) * np.sin(turn), np.cos(tilt)], axis=-1).reshape(-1, 3)
    points = surface(out)
    corner = (np.arange(180)[:, None] * 361 + np.arange(360)).ravel()
    faces = np.concatenate([np.c_[corner, corner + 361, corner + 1], np.c_[corner + 1, corner + 361, corner + 362]])
    return points, faces, gap(points)[1]


def record(stream, runs, model):
    import rerun as rr

    from model import log_arm

    points, faces, normals = mesh()
    # Hills are light and valleys are dark, because the bumps are only 1.5 mm high.
    level = (np.linalg.norm(points - CENTER, axis=1) - RADIUS) / 0.0015
    colors = (np.array([120, 132, 150]) + level[:, None] * 55).astype(np.uint8)
    for root, run in runs.items():
        rows = np.arange(0, len(run['gap']), 20)
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, run['time'][rows], run['angles'][rows], root)
        stream.log(f'{root}/sphere', rr.Mesh3D(vertex_positions=points, triangle_indices=faces, vertex_normals=normals, vertex_colors=colors), static=True)
        stream.log(f'{root}/stand', rr.Boxes3D(centers=[[*CENTER[:2], (CENTER[2] - RADIUS) / 2]], sizes=[[0.05, 0.05, CENTER[2] - RADIUS + 0.01]], colors=(110, 115, 125), fill_mode='solid'), static=True)
        line = (run['tips'] + run['normals'] * 0.0015)[::20]
        strips = np.stack([line[:-1], line[1:]], axis=1)
        hues = [(40, 170, 90) if abs(g) <= GOOD else (210, 40, 50) if g < 0 else (240, 180, 0) for g in run['gap'][::20]]
        for i in rows:
            stream.set_time('time', duration=run['time'][i])
            stream.log(f'{root}/tool', rr.LineStrips3D([[flange(run['angles'][i])[0], run['tips'][i]]], colors=(60, 65, 75), radii=0.003))
            if i % 60 == 0 and i:
                stream.log(f'{root}/path', rr.LineStrips3D(strips[:i // 20], colors=hues[:i // 20], radii=0.0013))
        name, color = NAMES[root]
        for plot in ('gap', 'speed'):
            stream.log(f'{plot}/{root}', rr.SeriesLines(colors=color, names=name, widths=2), static=True)
            stream.send_columns(f'{plot}/{root}', indexes=[rr.TimeColumn('time', duration=run['time'][::4])], columns=rr.Scalars.columns(scalars=run[plot][::4]))


def eye():
    import rerun.blueprint as rrb
    return rrb.EyeControls3D(position=(0.60, 0.17, 0.42), look_target=(0.31, -0.05, 0.245), eye_up=(0, 0, 1))


if __name__ == '__main__':
    arguments, folder = sys.argv[1:], None
    if arguments[:1] == ['--csv']:
        folder, arguments = Path(arguments[1]), arguments[2:]
    making = arguments[-1:] and arguments[-1].endswith('.rrd')
    if len(arguments) < 2 or making and (folder or len(arguments) != 4):
        raise SystemExit(__doc__)
    speed, paths = (40.0, arguments[:2]) if making else (float(arguments[0]), arguments[1:])
    runs = []
    for path in paths:
        run = trace(path, speed)
        show(path, run)
        runs.append(run)
        if folder:
            with open(folder / f'arm-bumpy-{Path(path).stem}.csv', 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', 'x_mm', 'y_mm', 'z_mm', 'gap_mm', 'speed_mm_s', 'tilt_deg', 'max_joint_acceleration_rad_s2'])
                for i in range(len(run['time'])):
                    writer.writerow([f"{run['time'][i]:.3f}", *(f'{x * 1000:.3f}' for x in run['tips'][i]), f"{run['gap'][i]:.4f}",
                                     f"{run['speed'][i]:.2f}", f"{run['tilt'][i]:.2f}", f"{run['acceleration'][i]:.2f}"])
    if making:
        import rerun as rr
        import rerun.blueprint as rrb

        output = Path(arguments[3])
        if output.exists():
            raise SystemExit(f'Output exists: {output}')
        with rr.RecordingStream('wmx3-r2-arm-bumpy') as stream:
            stream.save(output)
            record(stream, dict(zip(NAMES, runs)), Path(arguments[2]))
            grid = rrb.LineGrid3D(spacing=0.1)
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Vertical(*(rrb.Spatial3DView(origin=root, name=name, line_grid=grid, eye_controls=eye()) for root, (name, _) in NAMES.items())),
                    rrb.Vertical(
                        rrb.TimeSeriesView(origin='gap', name='Gap between the tool and the surface [mm]', plot_legend=rrb.Corner2D.RightTop),
                        rrb.TimeSeriesView(origin='speed', name='Tool speed [mm/s]', plot_legend=rrb.PlotLegend(visible=False))),
                    column_shares=[1, 1]),
                rrb.TimePanel(state='collapsed', loop_mode='all'),
                rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
