"""Show two CSV files of record_joints.py and two_boxes.py side by side in a Rerun recording, from A to B.

Usage: python two_boxes_to_rrd.py <space in meters> <CSV file> <name> <CSV file> <name> <movensys-manipulator directory> <new RRD file>
       python two_boxes_to_rrd.py <space in meters> <CSV file> <movensys-manipulator directory>
The second form only prints where the hand passes the boxes and the smallest distance, for every move between A and B.
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from box_to_rrd import BOX_CENTER, BOX_SIZE, A, B, distance, surface
from kinematics import flange
from model import ASSETS, log_arm, read, split
from sudden_to_rrd import GRAY, GREEN, ORANGE, RED, ROOTS, view

TOP = 1.0


def boxes(space):
    low = BOX_SIZE[2]
    height = TOP - low - space
    return [(BOX_SIZE, BOX_CENTER), (np.array([*BOX_SIZE[:2], height]), np.array([*BOX_CENTER[:2], TOP - height / 2]))]


def crossings(path):
    """Rows of each move between A and B, from the first one that starts at A. A stop between the boxes does not end a move."""
    seconds, angles = read(path)
    tips = np.array([flange(a)[0] for a in angles])
    found, begin = [], None
    at_end = [min(np.linalg.norm(tip - end) for end in (A, B)) < 0.005 for tip in tips]
    for first, last in split(angles):
        if begin is None and at_end[first] and (found or np.linalg.norm(tips[first] - A) < 0.005):
            begin = first
        if begin is not None and at_end[last]:
            found.append((begin, last))
            begin = None
    return seconds, angles, tips, found


def surfaces(model):
    return [surface(model / ASSETS / f'Link{i}.STL') for i in range(1, 7)]


def show(space, path, links):
    seconds, angles, tips, found = crossings(path)
    for first, last in found:
        gap = min(distance(links, a, boxes(space)) for a in angles[first:last + 1:3])
        at = first + np.abs(tips[first:last + 1, 1] - BOX_CENTER[1]).argmin()
        inside = abs(tips[at, 0] - BOX_CENTER[0]) <= BOX_SIZE[0] / 2 and BOX_SIZE[2] <= tips[at, 2] <= BOX_SIZE[2] + space
        print(f'{seconds[last] - seconds[first]:5.2f} s, {"between the boxes" if inside else "elsewhere        "}, hand at x {tips[at, 0]:.2f} z {tips[at, 2]:.2f} m, smallest distance {gap:4.0f} mm')


def record(stream, space, runs, model):
    links, last_time = surfaces(model), 0
    for root, (path, name), color in zip(ROOTS, runs, (ORANGE, GREEN)):
        seconds, angles, tips, found = crossings(path)
        first, last = found[-1]  # The arm may have come back from B before.
        first, last = max(first - 30, 0), min(last + 50, len(seconds))
        seconds, angles, tips = seconds[first:last] - seconds[first], angles[first:last], tips[first:last]
        stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, seconds, angles, root)
        stream.log(f'{root}/points', rr.Points3D([A, B], radii=0.012, colors=GRAY, labels=['A', 'B'], show_labels=True), static=True)
        stream.log(f'{root}/box', rr.Boxes3D(
            sizes=[s for s, _ in boxes(space)], centers=[c for _, c in boxes(space)], colors=(120, 150, 200), fill_mode='solid'), static=True)
        for i, t in enumerate(seconds):
            stream.set_time('time', duration=t)
            if i % 4 == 3 or i == len(seconds) - 1:
                stream.log(f'{root}/path', rr.LineStrips3D([tips[:i + 1]], colors=color, radii=0.004))
            if i % 2 == 0:
                stream.log(f'distance/{root}', rr.Scalars(distance(links, angles[i], boxes(space))))
        stream.log(f'distance/{root}', rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
        last_time = max(last_time, seconds[-1])
    stream.log('distance/touch', rr.SeriesLines(colors=RED, names='0 mm', widths=1), static=True)
    for t in (0, last_time):
        stream.set_time('time', duration=t)
        stream.log('distance/touch', rr.Scalars(0))


if __name__ == '__main__':
    if len(sys.argv) not in (4, 8):
        raise SystemExit(__doc__)
    space = float(sys.argv[1])
    if len(sys.argv) == 4:
        show(space, sys.argv[2], surfaces(Path(sys.argv[3])))
        raise SystemExit
    runs, model, output = [(sys.argv[2], sys.argv[3]), (sys.argv[4], sys.argv[5])], Path(sys.argv[6]), Path(sys.argv[7])
    if output.exists():
        raise SystemExit(f'Output exists: {output}')
    with rr.RecordingStream('wmx3-r2-arm-two-boxes') as stream:
        stream.save(output)
        record(stream, space, runs, model)
        stream.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Horizontal(*(view(root, name) for root, (_, name) in zip(ROOTS, runs))),
                rrb.TimeSeriesView(origin='distance', name='Distance between the arm and the nearest box [mm]'),
                row_shares=[3, 2]),
            rrb.TimePanel(state='collapsed', loop_mode='all'),
            rrb.BlueprintPanel(state='collapsed'), rrb.SelectionPanel(state='collapsed')))
