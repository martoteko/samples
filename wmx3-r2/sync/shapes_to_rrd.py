"""How far the tip was from the mark on the table, from CSV files of record_axes.

Usage: python shapes_to_rrd.py <CSV file> ...                                   prints the values
       python shapes_to_rrd.py <CSV file> ... --csv <directory>                 also writes a small CSV file for each file
       python shapes_to_rrd.py <CSV of one trajectory> <CSV of two> <movensys-manipulator directory> <new RRD file>
The printed values use every cycle (1 ms), and the files hold every 20th one.
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from flower import CENTER, TOOL
from shapes import MIDDLE, RADIUS, from_mark
from table_to_rrd import BLUE, CYCLE, GRAY, ORANGE, STEP, read

GREEN, RED, DARK = (40, 150, 80), (200, 60, 60), (40, 45, 55)


def analyze(path):
    positions, velocities = read(path, 8)
    moving = [np.flatnonzero(np.abs(velocities[:, c]).max(axis=1) > 1e-7) for c in (slice(0, 6), slice(6, 8))]
    away = from_mark(positions)
    return dict(path=path, positions=positions, away=away * 1000, error=np.linalg.norm(away, axis=1) * 1000,
                start=moving[1][0] - moving[0][0], end=[m[-1] * CYCLE for m in moving],
                speed=np.linalg.norm(velocities[:, 6:], axis=1).max())


def write(run, directory):
    tip = run["positions"][:, 6:] * 1000 + run["away"]
    table = np.column_stack([np.arange(len(tip)) * CYCLE, run["positions"], tip, run["error"]])[::STEP]
    with open(Path(directory) / Path(run["path"]).name, "x") as f:
        f.write("seconds," + ",".join(f"joint{i}" for i in range(1, 7)) + ",table_x,table_y,tip_x_mm,tip_y_mm,off_mark_mm\n")
        f.writelines(f"{r[0]:.2f}," + ",".join(f"{x:.6f}" for x in r[1:9]) + f",{r[9]:.4f},{r[10]:.4f},{r[11]:.5f}\n" for r in table)


def record(run, split, model, path):
    import rerun as rr
    import rerun.blueprint as rrb

    from model import log_arm

    pick = np.minimum(np.arange(len(run["positions"]) // 40 + 2) * 40, len(run["positions"]) - 1)
    other = np.minimum(pick, len(split["positions"]) - 1)
    rows, seconds, height = run["positions"][pick], np.arange(len(pick)) * 0.04, CENTER[2]
    tip, table = rows[:, 6:] + run["away"][pick] / 1000, rows[:, 6:]
    flat = lambda points, z: np.column_stack([points, np.full(len(points), z)])
    with rr.RecordingStream("wmx3_r2_arm_shapes") as stream:
        stream.save(path)
        for view in ("cell", "path", "mark"):
            stream.log(view, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        log_arm(stream, model, seconds, rows[:, :6], "cell")

        def box(name, centers, sizes, color):
            stream.log(f"cell/{name}", rr.Boxes3D(centers=centers, sizes=sizes, colors=color, fill_mode="solid"), static=True)

        def cross(size, z):
            return [[[-size, 0, z], [size, 0, z]], [[0, -size, z], [0, size, z]]]

        x, y = MIDDLE
        box("bridge", [[-0.02, 0, -0.03], [-0.02, 0.6, -0.2], [-0.02, -0.6, -0.2]], [[0.18, 1.28, 0.06], [0.18, 0.08, 0.34], [0.18, 0.08, 0.34]], GRAY)
        box("link0/" + "/".join(f"link{i}" for i in range(1, 7)) + "/pen", [[0, 0, TOOL / 2]], [[0.014, 0.014, TOOL]], ORANGE)
        box("rails", [[x, 0.16, height - 0.13], [x, -0.16, height - 0.13]], [[0.7, 0.05, 0.03]] * 2, (60, 65, 75))
        box("x/stage", [[x, 0, height - 0.095]], [[0.16, 0.7, 0.04]], (130, 140, 155))
        box("x/y/plate", [[x, y, height - 0.045]], [[0.36, 0.36, 0.05]], (165, 175, 190))
        box("x/y/sheet", [[x, y, height - 0.012]], [[0.32, 0.32, 0.016]], (250, 250, 245))
        stream.log("cell/x/y/mark", rr.LineStrips3D(np.array(cross(0.06, height - 0.002)) + [x, y, 0], colors=BLUE, radii=0.003), static=True)
        # The view of the mark is in millimeters.
        circle = np.column_stack([np.cos(np.linspace(0, 2 * np.pi, 73)), np.sin(np.linspace(0, 2 * np.pi, 73)), np.zeros(73)])
        stream.log("mark/rings", rr.LineStrips3D([circle * r for r in (2, 4)], colors=(185, 190, 200), radii=0.03), static=True)
        stream.log("mark/cross", rr.LineStrips3D(cross(5, 0), colors=BLUE, radii=0.045), static=True)
        for name, error, color in (("one", run["error"][pick], GREEN), ("split", split["error"][other], RED)):
            stream.log(f"error/{name}", rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
            stream.send_columns(f"error/{name}", indexes=[rr.TimeColumn("time", duration=seconds)], columns=rr.Scalars.columns(scalars=error))
        for i, t in enumerate(seconds):
            stream.set_time("time", duration=t)
            stream.log("cell/x", rr.Transform3D(translation=[rows[i, 6], 0, 0]))
            stream.log("cell/x/y", rr.Transform3D(translation=[0, rows[i, 7], 0]))
            part = slice(0, i + 1) if i else [0, 0]
            for name, points, color, thick, z in (("table", table, BLUE, 0.0036, 0.0), ("tip", tip, ORANGE, 0.0013, 0.01)):
                stream.log(f"path/{name}", rr.LineStrips3D([flat(points, z)[part]], colors=color, radii=thick))
                stream.log(f"path/{name}_now", rr.Points3D([flat(points, z + 0.005)[i]], colors=color, radii=2.2 * thick))
            for name, away, color, size, z in (("split", split["away"][other[i]], RED, 0.35, 0.2), ("one", run["away"][pick[i]], GREEN, 0.35, 0.4)):
                stream.log(f"mark/{name}", rr.Points3D([[*away, z]], colors=color, radii=size))
        above = lambda distance: rrb.EyeControls3D(position=(-0.001 * distance, 0, distance), look_target=(0, 0, 0), eye_up=(1, 0, 0))
        eye = rrb.EyeControls3D(position=(1.2, -0.72, 0.62), look_target=(0.27, 0.0, -0.05), eye_up=(0, 0, 1))
        grid = rrb.LineGrid3D(visible=False)
        span = rr.TimeRange(rr.TimeRangeBoundary.absolute(seconds=0), rr.TimeRangeBoundary.absolute(seconds=14.0))
        stream.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Horizontal(
                    rrb.Spatial3DView(origin="cell", name="The tip follows the mark on the table", line_grid=grid, eye_controls=eye),
                    rrb.Vertical(
                        rrb.Spatial3DView(origin="path", name="Table: blue, tip: orange", line_grid=grid, eye_controls=above(0.3)),
                        rrb.Spatial3DView(origin="mark", name="Tip seen from the mark (rings: 2 and 4 mm)", line_grid=grid, eye_controls=above(13))),
                    column_shares=[1.5, 1]),
                rrb.TimeSeriesView(origin="error", name="From the mark to the tip [mm]: one trajectory (green), two trajectories (red)", plot_legend=rrb.PlotLegend(visible=False),
                                   axis_x=rrb.TimeAxis(view_range=span), axis_y=rrb.ScalarAxis(range=(-0.05 * split["error"].max(), 1.1 * split["error"].max()))),
                row_shares=[3.2, 1]),
            rrb.TimePanel(state="collapsed", loop_mode="all"), rrb.BlueprintPanel(state="hidden"), rrb.SelectionPanel(state="hidden")))


if __name__ == "__main__":
    arguments = sys.argv[1:]
    if len(arguments) == 4 and arguments[3].endswith(".rrd"):
        record(analyze(arguments[0]), analyze(arguments[1]), arguments[2], arguments[3])
    else:
        directory = arguments[arguments.index("--csv") + 1] if "--csv" in arguments else None
        files = arguments[:arguments.index("--csv")] if directory else arguments
        with ProcessPoolExecutor(4) as pool:
            for run in pool.map(analyze, files):
                print(f"{Path(run['path']).stem}: the table starts {run['start']:+d} ms after the arm, off the mark up to {run['error'].max():.5f} mm "
                      f"and {run['error'][-1]:.5f} mm at the end, arm moves until {run['end'][0]:.3f} s and table until {run['end'][1]:.3f} s, "
                      f"table speed up to {run['speed'] * 1000:.0f} mm/s")
                if directory:
                    write(run, directory)
