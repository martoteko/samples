"""How far the pen was from the line on the sheet, from CSV files of record_axes.

Usage: python table_to_rrd.py <CSV file> ...                                    prints the values
       python table_to_rrd.py <CSV file> ... --csv <directory>                  also writes a small CSV file for each file
       python table_to_rrd.py <CSV file> <movensys-manipulator directory> <new RRD file>
The printed values use every cycle (1 ms), and the files hold every 20th one.
"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from flower import ARM_RADIUS, CENTER, TABLE_RADIUS, TOOL, figure, mark

STEP, CYCLE = 20, 0.001
LINE = figure(np.linspace(0, 2 * np.pi, 20001))
ORANGE, BLUE, GRAY = (235, 120, 30), (70, 120, 190), (95, 100, 110)


def read(path, axes):
    """Positions and velocities from one cycle before the last motion until its end."""
    with open(path, newline="") as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    count = (rows.shape[1] - 1) // 2
    positions, velocities = rows[:, 1:1 + count][:, :axes], rows[:, 1 + count:][:, :axes]
    moving = np.flatnonzero(np.abs(velocities).max(axis=1) > 1e-7)
    last = np.flatnonzero(np.diff(moving) > 500)  # Only the last motion counts.
    first = moving[last[-1] + 1] if len(last) else moving[0]
    return positions[max(first - 1, 0):moving[-1] + 2], velocities[max(first - 1, 0):moving[-1] + 2]


def from_line(points):
    """Distance of each point from the line of the flower."""
    a, d = LINE[:-1], np.diff(LINE, axis=0)
    result = []
    for p in points:
        away = np.linalg.norm(LINE - p, axis=1)
        near = np.flatnonzero(away < away.min() + 1e-4)  # The line crosses itself, so look at every part that is close.
        k = np.unique(np.clip(np.r_[near - 1, near], 0, len(a) - 1))
        along = np.clip(((p - a[k]) * d[k]).sum(axis=1) / (d[k]**2).sum(axis=1), 0, 1)
        result.append(np.linalg.norm(a[k] + d[k] * along[:, None] - p, axis=1).min())
    return np.array(result)


def analyze(path):
    positions, velocities = read(path, 8)
    moving = [np.flatnonzero(np.abs(velocities[:, c]).max(axis=1) > 1e-7) for c in (slice(0, 6), slice(6, 8))]
    points = mark(positions)
    return dict(path=path, positions=positions, points=points, error=from_line(points) * 1000,
                start=(moving[1][0] - moving[0][0]), end=[m[-1] * CYCLE for m in moving],
                jump=np.abs(np.diff(velocities, axis=0)).max(axis=0) / CYCLE)


def write(run, directory):
    table = np.column_stack([np.arange(len(run["points"])) * CYCLE, run["positions"], run["points"] * 1000, run["error"]])[::STEP]
    with open(Path(directory) / Path(run["path"]).name, "x") as f:
        f.write("seconds," + ",".join(f"joint{i}" for i in range(1, 7)) + ",table_x,table_y,pen_x_mm,pen_y_mm,off_line_mm\n")
        f.writelines(f"{r[0]:.2f}," + ",".join(f"{x:.6f}" for x in r[1:9]) + f",{r[9]:.4f},{r[10]:.4f},{r[11]:.5f}\n" for r in table)


def record(run, model, path):
    import rerun as rr
    import rerun.blueprint as rrb

    from model import log_arm

    rows = run["positions"][np.minimum(np.arange(len(run["positions"]) // 40 + 2) * 40, len(run["positions"]) - 1)]
    seconds, height = np.arange(len(rows)) * 0.04, CENTER[2]
    line = np.column_stack([mark(rows) + CENTER[:2], np.full(len(rows), height - 0.001)])
    with rr.RecordingStream("wmx3_r2_arm_table") as stream:
        stream.save(path)
        stream.log("cell", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, seconds, rows[:, :6], "cell")

        def box(name, centers, sizes, color):
            stream.log(f"cell/{name}", rr.Boxes3D(centers=centers, sizes=sizes, colors=color, fill_mode="solid"), static=True)

        box("bridge", [[-0.02, 0, -0.03], [-0.02, 0.6, -0.2], [-0.02, -0.6, -0.2]], [[0.18, 1.28, 0.06], [0.18, 0.08, 0.34], [0.18, 0.08, 0.34]], GRAY)
        box("link0/" + "/".join(f"link{i}" for i in range(1, 7)) + "/pen", [[0, 0, TOOL / 2]], [[0.014, 0.014, TOOL]], ORANGE)
        box("rails", [[CENTER[0], 0.22, height - 0.13], [CENTER[0], -0.22, height - 0.13]], [[0.95, 0.05, 0.03]] * 2, (60, 65, 75))
        box("x/stage", [[CENTER[0], 0, height - 0.095]], [[0.16, 0.95, 0.04]], (130, 140, 155))
        side = 2 * (TABLE_RADIUS + ARM_RADIUS) + 0.1
        box("x/y/plate", [[CENTER[0], 0, height - 0.045]], [[side + 0.04, side + 0.04, 0.05]], (165, 175, 190))
        box("x/y/sheet", [[CENTER[0], 0, height - 0.012]], [[side, side, 0.016]], (250, 250, 245))
        pen = line[:, 0] - CENTER[0] + rows[:, 6]
        for name, values, color in (("pen", pen, ORANGE), ("table", rows[:, 6], BLUE)):
            stream.log(f"x/{name}", rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
            stream.send_columns(f"x/{name}", indexes=[rr.TimeColumn("time", duration=seconds)], columns=rr.Scalars.columns(scalars=values))
        for i, t in enumerate(seconds):
            stream.set_time("time", duration=t)
            stream.log("cell/x", rr.Transform3D(translation=[rows[i, 6], 0, 0]))
            stream.log("cell/x/y", rr.Transform3D(translation=[0, rows[i, 7], 0]))
            stream.log("cell/x/y/line", rr.LineStrips3D([line[:i + 1]] if i else [line[:1].repeat(2, axis=0)], colors=ORANGE, radii=0.0025))
        eye = rrb.EyeControls3D(position=(1.2, -0.8, 0.72), look_target=(0.27, 0.02, -0.06), eye_up=(0, 0, 1))
        span = rr.TimeRange(rr.TimeRangeBoundary.absolute(seconds=0), rr.TimeRangeBoundary.absolute(seconds=14.5))
        stream.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Spatial3DView(origin="cell", name="One trajectory for 8 axes: 6 of the arm, 2 of the table", line_grid=rrb.LineGrid3D(visible=False), eye_controls=eye),
                rrb.TimeSeriesView(origin="x", name="x of the pen (orange) and of the table (blue) [m]", plot_legend=rrb.PlotLegend(visible=False),
                                   axis_x=rrb.TimeAxis(view_range=span), axis_y=rrb.ScalarAxis(range=(-0.25, 0.25))),
                row_shares=[3.2, 1]),
            rrb.TimePanel(state="collapsed", loop_mode="all"), rrb.BlueprintPanel(state="hidden"), rrb.SelectionPanel(state="hidden")))


if __name__ == "__main__":
    arguments = sys.argv[1:]
    if len(arguments) == 3 and arguments[2].endswith(".rrd"):
        record(analyze(arguments[0]), arguments[1], arguments[2])
    else:
        directory = arguments[arguments.index("--csv") + 1] if "--csv" in arguments else None
        files = arguments[:arguments.index("--csv")] if directory else arguments
        with ProcessPoolExecutor(4) as pool:
            for run in pool.map(analyze, files):
                print(f"{Path(run['path']).stem}: the table starts {run['start']:+d} ms after the arm, off the line up to {run['error'].max():.5f} mm "
                      f"and {run['error'][-1]:.5f} mm at the end, arm moves until {run['end'][0]:.3f} s and table until {run['end'][1]:.3f} s, "
                      f"largest acceleration {run['jump'][:6].max():.1f} rad/s2 and {run['jump'][6:].max():.2f} m/s2")
                if directory:
                    write(run, directory)
