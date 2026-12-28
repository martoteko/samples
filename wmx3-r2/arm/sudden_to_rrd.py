"""Show two CSV files of sudden_box.py side by side in a Rerun recording. The time is 0 when the box appears.

Usage: python sudden_to_rrd.py <CSV file> <name> <CSV file> <name> <movensys-manipulator directory> <new RRD file>
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from box_to_rrd import BOX_CENTER, BOX_SIZE, A, B, distance, surface
from kinematics import flange
from model import ASSETS, log_arm, read

ROOTS = 'left', 'right'
ORANGE, GREEN, GRAY, RED, BLUE = (240, 120, 20), (40, 160, 80), (150, 150, 150), (220, 40, 40), (120, 150, 200)


def log_run(stream, root, path, name, model, links, color):
    seconds, columns = read(path)
    angles, box = columns[:, :6], columns[:, 6]
    seconds = seconds - seconds[box > 0][0]
    keep = np.r_[True, np.diff(seconds) > 0.001]
    seconds, angles, box = seconds[keep], angles[keep], box[keep]
    gaps = np.array([distance(links, a) for a in angles])
    tips = np.array([flange(a)[0] for a in angles])
    print(f'{name}: {gaps[box > 0][0]:.0f} mm from the box when it appears, smallest distance {gaps[box > 0].min():.0f} mm')
    stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    log_arm(stream, model, seconds, angles, root)
    stream.log(f'{root}/points', rr.Points3D([A, B], radii=0.012, colors=GRAY, labels=['A', 'B'], show_labels=True), static=True)
    shown = None
    for i, t in enumerate(seconds):
        stream.set_time('time', duration=t)
        look = None if not box[i] else RED if gaps[i] <= 0 else BLUE  # The box is red while the arm is inside.
        if look is not None and look != shown:
            stream.log(f'{root}/box', rr.Boxes3D(sizes=[BOX_SIZE], centers=[BOX_CENTER], colors=look, fill_mode='solid'))
        shown = look
        if i % 4 == 3 or i == len(seconds) - 1:
            stream.log(f'{root}/path', rr.LineStrips3D([tips[:i + 1]], colors=color, radii=0.004))
        stream.log(f'distance/{root}', rr.Scalars(gaps[i]))
    stream.log(f'distance/{root}', rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
    return seconds[0], seconds[-1]


def record(stream, runs, model):
    links = [surface(model / ASSETS / f'Link{i}.STL') for i in range(1, 7)]
    ends = [log_run(stream, root, path, name, model, links, color)
            for root, (path, name), color in zip(ROOTS, runs, (ORANGE, GREEN))]
    stream.log('distance/touch', rr.SeriesLines(colors=RED, names='0 mm', widths=1), static=True)
    for t in (min(e[0] for e in ends), max(e[1] for e in ends)):
        stream.set_time('time', duration=t)
        stream.log('distance/touch', rr.Scalars(0))


def view(root, name):
    return rrb.Spatial3DView(
        origin=root, name=name, line_grid=rrb.LineGrid3D(spacing=0.1),
        eye_controls=rrb.EyeControls3D(position=(1.35, 0.35, 0.95), look_target=(0.1, -0.02, 0.32), eye_up=(0, 0, 1)))


if __name__ == '__main__':
    if len(sys.argv) != 7:
        raise SystemExit(__doc__)
    runs, model, output = [(sys.argv[1], sys.argv[2]), (sys.argv[3], sys.argv[4])], Path(sys.argv[5]), Path(sys.argv[6])
    if output.exists():
        raise SystemExit(f'Output exists: {output}')
    with rr.RecordingStream('wmx3-r2-arm-sudden-box') as stream:
        stream.save(output)
        record(stream, runs, model)
        stream.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Horizontal(*(view(root, name) for root, (_, name) in zip(ROOTS, runs))),
                rrb.TimeSeriesView(origin='distance', name='Distance between the arm and the box [mm]'),
                row_shares=[3, 2]),
            rrb.TimePanel(state='collapsed', loop_mode='all'),
            rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
