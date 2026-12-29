"""Replay coordinated.csv and linear.csv as two XY stages with rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp
import analysis_views as analysis

MODES = ("coordinated", "linear")
TITLES = ("A  Coordinated positioning", "B  Linear interpolation")
BLUE, AMBER, WHITE = (38, 173, 223), (255, 134, 35), (176, 192, 206)


def load(directory, mode):
    with (directory / f"{mode}.csv").open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    cycles = np.array([int(row["cycle"]) for row in rows])
    if not np.all(np.diff(cycles) == 1) or any(float(r["cycle_ms"]) != 1 for r in rows):
        raise ValueError("Expected contiguous 1 ms records")
    xy = {field: np.array([[float(r[field]), float(r["axis1_" + field])] for r in rows])
          for field in ("command", "feedback")}
    starts = [i for i, r in enumerate(rows) if float(r["velocity"]) > 0]
    if not starts:
        raise ValueError(f"{mode}: missing positive X velocity")
    start = starts[0]
    ms = cycles - cycles[start]
    # Compare elapsed times. Raw cycles have different origins.
    w = (ms >= -10) & (ms <= 410)
    xy = {k: v[w] for k, v in xy.items()}
    if (not np.array_equal(ms[w], np.arange(-10, 411))
            or not np.allclose(xy["command"][[0, -1]], [[0, 0], [1000, 500]])
            or not all(np.isfinite(p).all() for p in xy.values())):
        raise ValueError("This example assumes a move from (0,0) to (1000,500)")
    return ms[w], cycles[w], xy


def model():
    """Base, X carriage and Y table. Each box has a center, size and color."""
    steel, dark, alloy = (122, 148, 172), (39, 59, 83), (194, 210, 224)
    fixed = [((500, 250, 0), (1440, 900, 74), dark),
             ((500, 250, 43), (1420, 880, 12), steel)]
    x = [((0, 250, 133), (300, 860, 46), (57, 91, 123))]
    y = [((0, 0, 240), (204, 190, 48), BLUE),
         ((0, 0, 269), (176, 164, 10), alloy),
         ((0, 0, 291), (56, 56, 34), dark),
         ((0, 0, 318), (32, 32, 20), BLUE)]
    for side in (-1, 1):
        track = 250 + side * 320
        fixed.extend([((500, track, 66), (1360, 58, 34), alloy),
                      ((500, track, 85), (1360, 24, 4), dark)])
        x.extend([((0, track, 98), (236, 108, 24), dark),
                  ((side * 81, 250, 173), (40, 800, 34), alloy)])
        y.append(((side * 81, 0, 203), (56, 146, 26), dark))
        for other in (-1, 1):
            fixed.append(((500 + other * 669, 250 + side * 398, 53), (36, 36, 8), dark))
            y.append(((side * 62, other * 58, 277), (14, 14, 6), dark))
    return fixed, x, y


def log_case(directory, mode, title):
    ms, cycles, xy = load(directory, mode)
    indexes = [rr.TimeColumn("since_axis0_start", duration=ms / 1000.0),
               rr.TimeColumn("cycle_counter", sequence=cycles)]
    base = mode + "/stage"
    rr.log(base, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    for path, parts in zip(("/base", "/x/body", "/x/y/body"), model()):
        centers, sizes, colors = zip(*parts)
        rr.log(base + path, rr.Boxes3D(centers=centers, sizes=sizes, colors=colors,
                                      fill_mode="Solid"), static=True)
    # The Y table inherits X translation from its parent. Apply only Y here.
    fx, fy = xy["feedback"].T
    zero = np.zeros_like(fx)
    for path, shift in [("/x", [fx, zero, zero]), ("/x/y", [zero, fy, zero])]:
        rr.send_columns(base + path, indexes=indexes,
                        columns=rr.Transform3D.columns(translation=np.column_stack(shift)))
    for name, points, color, radius in (
        ("reference", np.array([[0, 0], [1000, 500]]), WHITE, 3),
        ("command", xy["command"], AMBER, 1.6),
    ):
        rr.log(base + "/" + name, rr.LineStrips3D([np.c_[points, np.full(len(points), 332)]],
               colors=color, radii=rr.Radius.ui_points(radius)), static=True)
        rr.log(mode + "/xy/" + name, rr.LineStrips2D([points * [1, -1]], colors=color,
               radii=rr.Radius.ui_points(radius)), static=True)
    analysis.log_positions(mode, xy, slice(None), indexes)
    deviation = (xy["command"][:, 1] * 2 - xy["command"][:, 0]) / np.sqrt(5)
    rr.log(mode + "/error/normal", rr.SeriesLines(names="Signed distance", colors=AMBER), static=True)
    rr.send_columns(mode + "/error/normal", indexes=indexes,
                    columns=rr.Scalars.columns(scalars=deviation))
    note = analysis.summary(mode, 1, deviation)
    top = bp.Spatial3DView(name=title + "  |  Feedback", origin="/" + base,
            line_grid=False, background=[19, 28, 42],
            eye_controls=bp.EyeControls3D(kind="Orbital", position=[905, -900, 1155],
                                             look_target=[500, 250, 130], eye_up=[0, 0, 1]))
    plan = bp.Spatial2DView(name=title + "  |  XY",
                            origin=f"/{mode}/xy", visual_bounds=bp.VisualBounds2D(
                                x_range=[-55, 1055], y_range=[-555, 55]))

    def plot():
        return bp.TimeSeriesView(name="Command deviation from line", origin=f"/{mode}/error",
            axis_x=bp.TimeAxis(link="LinkToGlobal"), axis_y=bp.ScalarAxis(range=[-26, 26]))

    return top, plan, plot, note


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--output", type=Path, default=Path("xy-stage.rrd"))
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output file with --output")
    rr.init("WMX3 / XY stage")
    rr.save(args.output)
    left, right = [log_case(args.input, m, t) for m, t in zip(MODES, TITLES)]
    pages = [bp.Horizontal(*[bp.Vertical(side[i], side[2](), row_shares=[3, 1]) for side in (left, right)],
                           name=name) for i, name in enumerate(("3D", "Top view"))]
    rr.log("info", rr.TextDocument(
        "# XY stage  |  WMX3 Simulation\n\n"
        "Compare A (coordinated) and B (linear) at 120 ms in Top view. "
        "Gray shows the reference, orange the command and blue the simulated feedback.\n\n"
        "Signed deviation = (2Y - X) / sqrt(5) in command position units. "
        "Compare elapsed time. Cycle counters belong to separate runs.\n\n"
        + left[3] + right[3], media_type="text/markdown"), static=True)
    rr.send_blueprint(bp.Blueprint(
        bp.Tabs(*pages, bp.TextDocumentView(origin="/info", name="Measurements"), active_tab=0),
        bp.TimePanel(state="expanded", timeline="since_axis0_start", playback_speed=0.08, loop_mode="All"),
        collapse_panels=True))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
