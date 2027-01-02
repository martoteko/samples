"""How well two arms mirrored each other, from CSV files of record_axes.

Usage: python mirror_to_rrd.py <CSV file> ...                                   prints the values
       python mirror_to_rrd.py <CSV file> ... --csv <directory>                 also writes a small CSV file for each file
       python mirror_to_rrd.py <CSV with the common start> <CSV without it> <movensys-manipulator directory> <new RRD file>
The printed values use every cycle (1 ms), and the files hold every 20th one.
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from mirror import BOARD, DISTANCE, HEIGHT, THICKNESS, TOOL, reflect, tips
from table_to_rrd import CYCLE, GRAY, ORANGE, STEP, read

BLUE, GREEN, RED = (40, 110, 210), (40, 150, 80), (200, 60, 60)


def analyze(path):
    positions, velocities = read(path, 12)
    moving = [np.flatnonzero(np.abs(velocities[:, c]).max(axis=1) > 1e-7) for c in (slice(0, 6), slice(6, 12))]
    left, right = tips("left", positions[:, :6]), tips("right", positions[:, 6:])
    return dict(path=path, positions=positions, left=left, right=right, error=np.linalg.norm(reflect(right) - left, axis=1) * 1000,
                start=(moving[1][0] - moving[0][0]) if len(moving[0]) and len(moving[1]) else None,
                end=[m[-1] * CYCLE if len(m) else 0 for m in moving], speed=np.linalg.norm(np.diff(left, axis=0), axis=1).max() / CYCLE)


def write(run, directory):
    table = np.column_stack([np.arange(len(run["left"])) * CYCLE, run["positions"], run["left"] * 1000, run["right"] * 1000, run["error"]])[::STEP]
    names = [f"{side}_joint{i}" for side in ("left", "right") for i in range(1, 7)] + [f"{side}_{a}_mm" for side in ("left", "right") for a in "xyz"]
    with open(Path(directory) / Path(run["path"]).name, "x") as f:
        f.write("seconds," + ",".join(names) + ",mirror_error_mm\n")
        f.writelines(f"{r[0]:.2f}," + ",".join(f"{x:.6f}" for x in r[1:13]) + "," + ",".join(f"{x:.4f}" for x in r[13:19]) + f",{r[19]:.5f}\n" for r in table)


def record(run, free, model, path):
    import rerun as rr
    import rerun.blueprint as rrb

    from model import log_arm

    pick = np.minimum(np.arange(len(run["left"]) // 40 + 2) * 40, len(run["left"]) - 1)
    seconds, half = np.arange(len(pick)) * 0.04, 0.17
    with rr.RecordingStream("wmx3_r2_arm_mirror") as stream:
        stream.save(path)
        stream.log("cell", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        stream.log("face", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        stream.log("cell/right", rr.Transform3D(translation=[DISTANCE, 0, 0], mat3x3=[[-1, 0, 0], [0, -1, 0], [0, 0, 1]]), static=True)

        def box(name, centers, sizes, color):
            stream.log(f"cell/{name}", rr.Boxes3D(centers=centers, sizes=sizes, colors=color, fill_mode="solid"), static=True)

        for side, first, color in (("left", 0, ORANGE), ("right", 6, BLUE)):
            log_arm(stream, model, seconds, run["positions"][pick, first:first + 6], f"cell/{side}")
            box(f"{side}/link0/" + "/".join(f"link{i}" for i in range(1, 7)) + "/pen", [[0, 0, TOOL / 2]], [[0.014, 0.014, TOOL]], color)
            box(f"{side}/base", [[0, 0, -0.02]], [[0.22, 0.22, 0.04]], GRAY)
        x = BOARD + THICKNESS / 2
        corners = [[x, y, z] for y in (-half, half) for z in (HEIGHT - half, HEIGHT + half)]
        stream.log("cell/board", rr.Mesh3D(vertex_positions=corners, triangle_indices=[[0, 1, 2], [1, 3, 2]], albedo_factor=(200, 225, 240, 70)), static=True)
        box("frame", [[x, half, HEIGHT], [x, -half, HEIGHT], [x, 0, HEIGHT + half], [x, 0, HEIGHT - half], [x, 0, (HEIGHT - half) / 2 - 0.02]],
            [[0.02, 0.012, 2 * half]] * 2 + [[0.02, 2 * half + 0.012, 0.012]] * 2 + [[0.04, 0.04, HEIGHT - half]], GRAY)
        square = [[0, y, HEIGHT + z] for y, z in ((-half, -half), (half, -half), (half, half), (-half, half), (-half, -half))]
        stream.log("face/frame", rr.LineStrips3D([square], colors=GRAY, radii=0.002), static=True)
        for side, color, thick, front in (("left", ORANGE, 0.0028, 0.0), ("right", BLUE, 0.0009, -0.01)):
            points = run[side][pick]
            flat = points * [0, 1, 1] + [front, 0, 0]
            for i, t in enumerate(seconds):
                stream.set_time("time", duration=t)
                part = slice(0, i + 1) if i else [0, 0]
                stream.log(f"cell/line_{side}", rr.LineStrips3D([points[part]], colors=color, radii=0.0018))
                stream.log(f"face/line_{side}", rr.LineStrips3D([flat[part]], colors=color, radii=thick))
                stream.log(f"face/tip_{side}", rr.Points3D([flat[i] - [0.02, 0, 0]], colors=color, radii=2.5 * thick))
        for name, error, color in (("together", run["error"], GREEN), ("free", free["error"], RED)):
            stream.log(f"error/{name}", rr.SeriesLines(colors=color, names=name, widths=2.5), static=True)
            stream.send_columns(f"error/{name}", indexes=[rr.TimeColumn("time", duration=seconds)],
                                columns=rr.Scalars.columns(scalars=error[np.minimum(pick, len(error) - 1)]))
        eye = rrb.EyeControls3D(position=(x - 0.52, -0.92, 0.98), look_target=(x - 0.03, 0, 0.36), eye_up=(0, 0, 1))
        front = rrb.EyeControls3D(position=(-0.62, 0, HEIGHT), look_target=(0, 0, HEIGHT), eye_up=(0, 0, 1))
        span = rr.TimeRange(rr.TimeRangeBoundary.absolute(seconds=0), rr.TimeRangeBoundary.absolute(seconds=8.5))
        grid = rrb.LineGrid3D(visible=False)
        stream.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Horizontal(
                    rrb.Spatial3DView(origin="cell", name="Two arms, two splines, one start", line_grid=grid, eye_controls=eye),
                    rrb.Spatial3DView(origin="face", name="Left: orange, right: blue", line_grid=grid, eye_controls=front), column_shares=[2, 1]),
                rrb.TimeSeriesView(origin="error", name="Mirror error [mm]: started in the same cycle (green), without the trigger (red)", plot_legend=rrb.PlotLegend(visible=False),
                                   axis_x=rrb.TimeAxis(view_range=span), axis_y=rrb.ScalarAxis(range=(-0.05 * free["error"].max(), 1.1 * free["error"].max()))),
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
                start = "only one arm moved" if run["start"] is None else f"the right arm starts {run['start']:+d} ms after the left one"
                print(f"{Path(run['path']).stem}: {start}, mirror error up to {run['error'].max():.5f} mm and {run['error'][-1]:.5f} mm at the end, "
                      f"left moves until {run['end'][0]:.3f} s and right until {run['end'][1]:.3f} s, speed up to {run['speed'] * 1000:.0f} mm/s")
                if directory:
                    write(run, directory)
