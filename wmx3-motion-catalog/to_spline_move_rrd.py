"""Compare a spline with the same spline after one of its points is raised.

Usage: python to_spline_move_rrd.py <directory with CSV files> <new RRD file>

Prints, for each of the ten segments, how far the path moved and how far apart the axes are at the same time.
"""
import csv
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

METHODS = ["pointtime", "totaltime", "limited", "basis"]
RAISES = [20, 40]  # A raise is skipped when its CSV does not exist.
POINTS = [(0, 0), (100, 10), (200, 35), (300, 65), (400, 90), (500, 100), (600, 90), (700, 65), (800, 35), (900, 10), (1000, 0)]
BASE, MOVED = [140, 140, 140], [31, 119, 180]


def load(path):
    """Cycle numbers, XY command positions and velocities. Row k is k cycles after the start."""
    with path.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    # op_state can change a cycle before the position does, so the start is taken from the velocity.
    moving = [n for n, r in enumerate(rows) if any(float(r[f"axis{i}_velocity"]) for i in (0, 1))]
    rows = rows[moving[0] - 1:moving[-1] + 2]
    if float(rows[0]["cycle_ms"]) != 1:
        raise SystemExit(f"{path}: expected a 1 ms cycle")
    xy = np.array([[float(r[f"axis{i}_command"]) for i in (0, 1)] for r in rows])
    velocity = np.array([[float(r[f"axis{i}_velocity"]) for i in (0, 1)] for r in rows])
    if np.abs(xy[-1] - POINTS[-1]).max() > 1e-6:
        raise SystemExit(f"{path}: did not reach the last point")
    return [int(r["cycle"]) for r in rows], xy, velocity


def distance_to_path(points, path):
    """Shortest distance from each point to the polyline through the recorded cycles."""
    a, ab = path[:-1], np.diff(path, axis=0)
    length = (ab ** 2).sum(1)
    keep = length > 0
    a, ab, length = a[keep], ab[keep], length[keep]
    result = []
    for p in points:
        t = np.clip(((p - a) * ab).sum(1) / length, 0, 1)
        result.append(np.sqrt(((p - a - t[:, None] * ab) ** 2).sum(1).min()))
    return np.array(result)


def same_time_distance(moved, base):
    """After the base run ends, its last position is used."""
    index = np.minimum(np.arange(len(moved)), len(base) - 1)
    return np.sqrt(((moved - base[index]) ** 2).sum(1))


def arrival(xy):
    """Cycles until the last point is reached."""
    return int(np.argmax(np.abs(xy - xy[-1]).max(1) < 1e-6))


def by_segment(values, x):
    return [values[(x >= 100 * i - 1e-6) & (x <= 100 * (i + 1) + 1e-6)].max() for i in range(10)]


def main(source, output):
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    with rr.RecordingStream("wmx3-spline-move-point") as stream:
        stream.save(output)
        columns = []
        for method in METHODS:
            _, base, base_velocity = load(source / f"splinemove-{method}-0.csv")
            print(f"{method}: {arrival(base)} ms, axis acceleration {np.abs(np.diff(base_velocity, axis=0)).max() * 1000:.0f}")
            for raised in RAISES:
                file = source / f"splinemove-{method}-{raised}.csv"
                if not file.exists():
                    continue
                cycles, xy, velocity = load(file)
                path = distance_to_path(xy, base)
                time = same_time_distance(xy, base)
                acceleration = np.abs(np.diff(velocity, axis=0)).max(1) * 1000
                print(f"  +{raised}: {arrival(xy)} ms, axis acceleration {acceleration.max():.0f} at X {xy[acceleration.argmax()][0]:.0f}")
                print("    path     ", *(f"{v:7.3f}" for v in by_segment(path, xy[:, 0])))
                print("    same time", *(f"{v:7.3f}" for v in by_segment(time, xy[:, 0])))
                if raised != 20:
                    continue
                flip = lambda p: np.column_stack([p[:, 0], -p[:, 1]])  # The 2D view has Y down.
                points = np.array(POINTS, float)
                new = points.copy()
                new[5, 1] += raised
                stream.log(f"{method}/path/before", rr.LineStrips2D([flip(base)], colors=BASE, draw_order=1), static=True)
                stream.log(f"{method}/path/after", rr.LineStrips2D([flip(xy)], colors=MOVED, draw_order=2), static=True)
                stream.log(f"{method}/path/points_before", rr.Points2D(flip(points), colors=BASE, radii=4, draw_order=3), static=True)
                stream.log(f"{method}/path/points_after", rr.Points2D(flip(new), colors=MOVED, radii=3, draw_order=4), static=True)
                for name, title in (("path_distance", "from the old path"), ("same_time", "at the same time")):
                    stream.log(f"{method}/{name}", rr.SeriesLines(colors=MOVED, names=title), static=True)
                stream.log(f"{method}/x/after", rr.SeriesLines(colors=MOVED, names="X after"), static=True)
                for n, cycle in enumerate(cycles):
                    stream.set_time("time", duration=n / 1000)
                    stream.set_time("cycle_counter", sequence=cycle)
                    stream.log(f"{method}/path_distance", rr.Scalars(path[n]))
                    stream.log(f"{method}/same_time", rr.Scalars(time[n]))
                    stream.log(f"{method}/x/after", rr.Scalars(xy[n, 0]))
                axis = rrb.ScalarAxis(range=[0, 21])
                columns.append(rrb.Vertical(
                    rrb.Spatial2DView(origin=f"{method}/path", name=f"{method}: path (gray: before, blue: after)"),
                    rrb.TimeSeriesView(origin=f"{method}/path_distance", name="distance from the old path", axis_y=axis),
                    rrb.TimeSeriesView(origin=f"{method}/same_time", name="distance at the same time", axis_y=axis),
                    rrb.TimeSeriesView(origin=f"{method}/x", name="X position"),
                ))
        stream.send_blueprint(rrb.Blueprint(rrb.Grid(*columns, grid_columns=4), collapse_panels=True))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(Path(sys.argv[1]), Path(sys.argv[2]))
