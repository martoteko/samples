"""Replay WMX3 inspection outputs on a moving XY stage with rerun-sdk 0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp
from to_stage_rrd import model, AMBER, BLUE

SPEEDS = {"slow": 2000, "fast": 4000}
CONDITIONS = {"time": "A   Every 50 ms", "distance": "B   Every 200 units"}
MARKS = [200, 400, 600]


def load(path):
    with path.open(encoding="utf-8", newline="") as file:
        rows = list(csv.DictReader(file))

    def column(name, dtype=float):
        return np.array([row[name] for row in rows], dtype=dtype)

    cycle = column("cycle", int)
    bit = column("output_bit", int)
    cmd, fb = [np.column_stack([column(k), column("axis1_" + k)]) for k in ("command", "feedback")]
    start = np.flatnonzero(cmd[:, 0] > 0)
    if (not start.size or start[0] < 1 or not np.all(np.diff(cycle) == 1)
            or not np.all(column("cycle_ms") == 1) or not np.isfinite([cmd, fb]).all()
            or not np.isin(bit, [0, 1]).all() or bit[0] or bit[-1]):
        raise ValueError(f"{path}: expected complete 1 ms records and binary output")
    # Zero is the last stationary cycle before the first positive X command.
    first = start[0] - 1
    window = slice(first, first + 801)
    edges = np.flatnonzero(np.diff(bit) == 1) + 1 - first
    if (len(cycle[window]) != 801 or not np.allclose(cmd[first + 800], [1000, 500])
            or len(edges) != 3 or min(edges) < 1 or max(edges) > 800
            or bit[first + 800] or np.any(cmd[first + edges, 1])):
        raise ValueError(f"{path}: expected three pulses along X and a completed L path")
    return cycle[window], cmd[window], fb[window], bit[window], edges


def record(mode, title, data):
    cycles, cmd, fb, bit, edges = data
    ms = cycles - cycles[0]
    indexes = [rr.TimeColumn("elapsed", duration=ms / 1000),
               rr.TimeColumn("cycle_counter", sequence=cycles)]
    root = mode + "/stage"
    rr.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    for path, parts in zip(("/base", "/x/body", "/x/y/body"), model()):
        centers, sizes, colors = zip(*parts)
        rr.log(root + path, rr.Boxes3D(centers=centers, sizes=sizes, colors=colors,
                                      fill_mode="Solid"), static=True)
    for axis, path in enumerate(("/x", "/x/y")):
        shift = np.zeros((len(ms), 3))
        shift[:, axis] = fb[:, axis]
        rr.send_columns(root + path, indexes=indexes, columns=rr.Transform3D.columns(translation=shift))

    rr.log(root + "/path", rr.LineStrips3D([np.c_[cmd, ms * 0 + 345]],
           colors=BLUE, radii=rr.Radius.ui_points(1.5)), static=True)
    angle = np.linspace(0, 2 * np.pi, 49)
    rings = [np.c_[x + 38 * np.cos(angle), 38 * np.sin(angle), angle * 0 + 350] for x in MARKS]
    rr.log(root + "/targets", rr.LineStrips3D(rings, colors=(246, 250, 255),
           radii=rr.Radius.ui_points(2)), static=True)
    # Each dot first appears on the cycle of its rising edge and stays in world coordinates.
    for i, at in enumerate(edges):
        rr.set_time("elapsed", duration=int(at) / 1000)
        rr.set_time("cycle_counter", sequence=int(cycles[at]))
        rr.log(f"{root}/edge_{i+1}", rr.Points3D([[*cmd[at], 355]],
               colors=AMBER, radii=rr.Radius.ui_points(6), labels=[f"{cmd[at, 0]:.0f}"], show_labels=True))
    rr.reset_time()
    rr.log(mode + "/out", rr.SeriesLines(names="Output 0.0", colors=AMBER), static=True)
    rr.send_columns(mode + "/out", indexes=indexes, columns=rr.Scalars.columns(scalars=bit))
    stage = bp.Spatial3DView(origin="/" + root, name=title, line_grid=False, background=[19, 28, 42],
        eye_controls=bp.EyeControls3D(kind="Orbital", position=[500, -410, 1190],
                                     look_target=[500, 250, 130], eye_up=[0, 0, 1]))
    signal = bp.TimeSeriesView(name="Output 0.0", origin="/" + mode + "/out",
        axis_x=bp.TimeAxis(link="LinkToGlobal"), axis_y=bp.ScalarAxis(range=[-0.1, 1.2]))
    return bp.Vertical(stage, signal, row_shares=[3, 1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path, default=Path("inspection.rrd"))
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output file with --output")
    cases = {f"scan-{kind}-{speed}": load(args.input / f"scan-{kind}-{speed}.csv")
             for speed in SPEEDS for kind in CONDITIONS}
    rr.init("WMX3 / Inspection")
    rr.save(args.output)
    tabs = []
    for speed, value in SPEEDS.items():
        views = []
        for kind, title in CONDITIONS.items():
            mode = f"scan-{kind}-{speed}"
            cycles, cmd, fb, bit, edges = cases[mode]
            print(mode, "ms", edges, "command X", cmd[edges, 0], "feedback X", fb[edges, 0])
            views.append(record(mode, title, cases[mode]))
        tabs.append(bp.Horizontal(*views, name=f"Speed {value}"))
    rr.send_blueprint(bp.Blueprint(bp.Tabs(*tabs, active_tab=0),
        bp.TimePanel(state="expanded", timeline="elapsed", playback_speed=0.08, loop_mode="All"),
        collapse_panels=True))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
