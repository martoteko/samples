"""Turn a CSV file of record_joints.py and avoid_box.py into a Rerun recording with a 3D model of the arm and the box.

Usage: python box_to_rrd.py <CSV file> <movensys-manipulator directory> [<new RRD file>]
Without an RRD file, it only prints the smallest distance between the arm and the box in every move.
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from kinematics import JOINTS, flange, rotation
from model import ASSETS, log_arm, read, split

A, B = np.array([0.33, 0.25, 0.25]), np.array([0.33, -0.30, 0.25])
BOX_SIZE, BOX_CENTER = np.array([0.10, 0.10, 0.35]), np.array([0.40, 0.05, 0.175])
ORANGE, GREEN, GRAY, RED = (240, 120, 20), (40, 160, 80), (150, 150, 150), (220, 40, 40)


def surface(path, count=6000):
    """Random points on the surface of a binary STL file."""
    data = np.frombuffer(path.read_bytes()[84:], dtype=[("normal", "<3f4"), ("corners", "<9f4"), ("attribute", "<u2")])
    a, b, c = data["corners"].reshape(-1, 3, 3).astype(float).transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    random = np.random.default_rng(0)
    pick = random.choice(len(a), count, p=area / area.sum())
    u, v = random.random((2, count, 1))
    u, v = np.where(u + v > 1, 1 - u, u), np.where(u + v > 1, 1 - v, v)
    return a[pick] + u * (b - a)[pick] + v * (c - a)[pick]


def distance(points, angles, boxes=((BOX_SIZE, BOX_CENTER),)):
    """From the arm to the nearest box [mm]. Negative: how deep the arm is inside."""
    position, orientation, nearest = np.zeros(3), np.eye(3), np.inf
    for (xyz, rpy), angle, link in zip(JOINTS, angles, points):
        position = position + orientation @ np.array(xyz)
        orientation = orientation @ rotation(*rpy) @ rotation(0, 0, angle)
        for size, center in boxes:
            outside = np.abs(link @ orientation.T + position - center) - size / 2
            nearest = min(nearest, (np.linalg.norm(np.maximum(outside, 0), axis=1) + np.minimum(outside.max(axis=1), 0)).min())
    return nearest * 1000


if __name__ == '__main__':
    if len(sys.argv) not in (3, 4):
        raise SystemExit(__doc__)
    model = Path(sys.argv[2])
    seconds, angles = read(sys.argv[1])
    moves = split(angles)
    links = [surface(model / ASSETS / f"Link{i}.STL") for i in range(1, 7)]
    picked = np.arange(0, len(seconds), 3)
    gaps = np.interp(seconds, seconds[picked], [distance(links, angles[i]) for i in picked])
    for begin, end in moves:
        print(f"{seconds[begin]:6.2f} s: {seconds[end] - seconds[begin]:5.2f} s, smallest distance from the box {gaps[begin:end + 1].min():6.1f} mm")

    if len(sys.argv) == 4:
        output = Path(sys.argv[3])
        if output.exists():
            raise SystemExit(f"Output exists: {output}")
        if len(moves) != 4:
            raise SystemExit(f"Expected 4 moves, found {len(moves)}")
        last = min(len(seconds), moves[-1][1] + 30)
        tips = np.array([flange(a)[0] for a in angles])
        with rr.RecordingStream("wmx3-r2-arm-box") as stream:
            stream.save(output)
            stream.log("arm", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
            log_arm(stream, model, seconds[:last], angles[:last])
            stream.log("arm/points", rr.Points3D([A, B], radii=0.012, colors=GRAY, labels=["A", "B"], show_labels=True), static=True)
            touching = None
            for i in range(last):
                stream.set_time("time", duration=seconds[i])
                if (gaps[i] <= 0) != touching:  # The box is red while the arm is inside.
                    touching = gaps[i] <= 0
                    stream.log("arm/box", rr.Boxes3D(sizes=[BOX_SIZE], centers=[BOX_CENTER], colors=RED if touching else (120, 150, 200), fill_mode="solid"))
                stream.log("distance/box", rr.Scalars(gaps[i]))
            for name, (begin, end), color in (("line", moves[1], ORANGE), ("moveit", moves[2], GREEN)):
                for i in range(begin + 4, end + 4, 4):
                    i = min(i, end)
                    stream.set_time("time", duration=seconds[i])
                    stream.log(f"arm/path_{name}", rr.LineStrips3D([tips[begin:i + 1]], colors=color, radii=0.004))
            stream.log("distance/box", rr.SeriesLines(colors=(120, 150, 200), widths=2.5), static=True)
            stream.log("distance/touch", rr.SeriesLines(colors=RED, widths=1), static=True)
            for t in (seconds[0], seconds[last - 1]):
                stream.set_time("time", duration=t)
                stream.log("distance/touch", rr.Scalars(0))
            stream.send_blueprint(rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Spatial3DView(
                        origin="arm", name="CR3A", line_grid=rrb.LineGrid3D(spacing=0.1),
                        eye_controls=rrb.EyeControls3D(position=(1.35, 0.35, 0.95), look_target=(0.1, -0.02, 0.32), eye_up=(0, 0, 1))),
                    rrb.TimeSeriesView(origin="distance", name="Distance between the arm and the box [mm]", plot_legend=rrb.PlotLegend(visible=False)),
                    column_shares=[3, 2]),
                rrb.TimePanel(state="collapsed", loop_mode="all"),
                rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))
