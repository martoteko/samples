"""Replay a dispenser or a conveyor from Simulation CSVs with rerun-sdk 0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp
from to_stage_rrd import model, AMBER, BLUE

CASES = {
    "dispenser": {"corner-stop": "A   Radius 0", "corner-blend": "B   Radius 150"},
    "conveyor": {"sensor-stop-1000": "A   Speed 1000", "sensor-stop-2000": "B   Speed 2000"},
}
LIGHT, STEEL, DARK = (235, 240, 248), (135, 157, 180), (50, 79, 112)


def load(path, machine):
    with path.open(encoding="utf-8", newline="") as file:
        rows = list(csv.DictReader(file))

    def col(name):
        values = np.array([float(row[name]) for row in rows])
        if not np.isfinite(values).all():
            raise ValueError(f"Non-finite {name} in {path}")
        return values

    cycles = np.array([int(row["cycle"]) for row in rows])
    if not len(rows) or not np.all(col("cycle_ms") == 1) or not np.all(np.diff(cycles) == 1):
        raise ValueError(f"{path}: expected contiguous 1 ms samples")
    if machine == "dispenser":
        cmd, fb, velocity = [np.column_stack([col(k), col("axis1_" + k)])
                             for k in ("command", "feedback", "velocity")]
        speed = np.linalg.norm(velocity, axis=1)
        start = np.flatnonzero(velocity[:, 0] > 0)[0]
        closest = np.linalg.norm(cmd - [1000, 0], axis=1)
        i = closest.argmin()
        idle = np.flatnonzero((np.arange(len(rows)) > start) & (col("op_state") == 0))[0]
        if not np.allclose(cmd[[0, -1]], [[0, 0], [1000, 500]]):
            raise ValueError("Expected an L move from (0, 0) to (1000, 500)")
        print(path.name, f"closest {closest[i]:.2f} at {i-start} ms, speed {speed[i]:.2f}, Idle {idle-start} ms")
        data = dict(cmd=cmd, fb=fb, speed=speed)
        before, after = 0, 600
    else:
        cmd, fb, speed, bit = [col(k) for k in ("axis0_command", "axis0_feedback", "axis0_velocity", "input")]
        if not np.isin(bit, [0, 1]).all() or bit[0] or bit[-1] != 1 or np.any(np.diff(bit) < 0):
            raise ValueError("Expected one rising edge")
        start = np.flatnonzero(bit)[0]
        decel = np.flatnonzero(speed[start:] < speed[start])[0]
        stop = np.flatnonzero(speed[start:] == 0)[0]
        if speed[start] <= 0 or cmd[-1] >= 1500 or np.any(speed[start+stop:]):
            raise ValueError("Expected a stop after the sensor and before the programmed target")
        print(path.name, f"deceleration +{decel} ms, stopped +{stop} ms, travel {cmd[start+stop]-cmd[start]:g}")
        data = dict(cmd=cmd - cmd[start], fb=fb - fb[start], speed=speed, sensor=bit)
        before, after = 70, 240
    window = slice(start - before, start + after + 1)
    if start < before or start + after >= len(rows) or speed[start + after] != 0:
        raise ValueError(f"{path}: incomplete replay window")
    return cycles[window], cycles[window] - cycles[start], {k: v[window] for k, v in data.items()}


def boxes(path, parts):
    centers, sizes, colors = zip(*parts)
    rr.log(path, rr.Boxes3D(centers=centers, sizes=sizes, colors=colors, fill_mode="Solid"), static=True)


def dispenser(base, data):
    fixed, carriage, table = model()
    # The bracket carries a stepped nozzle above the XY reference plane.
    table.extend([((0, 65, 377), (34, 30, 206), DARK),
                  ((0, 32, 462), (40, 78, 24), STEEL),
                  ((0, 0, 454), (50, 50, 102), BLUE),
                  ((0, 0, 391), (32, 32, 24), LIGHT),
                  ((0, 0, 362), (13, 13, 34), AMBER)])
    for suffix, parts in zip(("/base", "/x/body", "/x/y/body"), (fixed, carriage, table)):
        boxes(base + suffix, parts)
    for name, points, color, radius in [
        ("reference", [[0, 0, 332], [1000, 0, 332], [1000, 500, 332]], LIGHT, 4),
        ("command", np.c_[data["cmd"], data["speed"] * 0 + 335], AMBER, 2),
    ]:
        rr.log(base + "/" + name, rr.LineStrips3D([points], colors=color,
               radii=rr.Radius.ui_points(radius)), static=True)
    return [500, -265, 1360], [500, 250, 150]


def conveyor(base, ms, data):
    track = [((40, 0, 0), (520, 158, 24), DARK), ((40, 0, 14), (504, 128, 5), STEEL)]
    for side in (-1, 1):
        track.extend([((40, side * 70, 17), (520, 10, 10), LIGHT),
                      ((0, side * 78, 33), (10, 15, 50), DARK)])
    for x in range(-200, 301, 25):
        track.append(((x, -70, 23), (2, 8, 2), DARK))
    boxes(base + "/track", track)
    # The leading face of the part crosses X=0 at the logged input edge.
    boxes(base + "/x/body", [((-31, 0, 37), (62, 76, 40), BLUE),
                             ((-31, 0, 58), (46, 56, 2), LIGHT),
                             ((-2, 0, 58), (4, 76, 2), AMBER)])
    for i in [0, np.flatnonzero(data["sensor"])[0]]:
        rr.set_time("elapsed", duration=int(ms[i]) / 1000)
        color = AMBER if data["sensor"][i] else STEEL
        rr.log(base + "/lamp", rr.Boxes3D(centers=[[0, -78, 64], [0, 78, 64]],
               sizes=[[12, 14, 12]] * 2, colors=color, fill_mode="Solid"))
    rr.reset_time()
    rr.log(base + "/origin", rr.LineStrips3D([[[0, -72, 60], [0, 72, 60]]],
           colors=LIGHT, radii=rr.Radius.ui_points(1)), static=True)
    return [40, -305, 308], [40, 0, 25]


def record(machine, directory, mode, title):
    cycles, ms, data = load(directory / (mode + ".csv"), machine)
    indexes = [rr.TimeColumn("elapsed", duration=ms / 1000),
               rr.TimeColumn("cycle_counter", sequence=cycles)]
    base = mode + "/stage"
    rr.log(base, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    is_xy = machine == "dispenser"
    eye, target = dispenser(base, data) if is_xy else conveyor(base, ms, data)
    for axis, values in enumerate(data["fb"].T if is_xy else [data["fb"]]):
        shift = np.zeros((len(ms), 3))
        shift[:, axis] = values
        rr.send_columns(base + ("/x" if not axis else "/x/y"), indexes=indexes,
                        columns=rr.Transform3D.columns(translation=shift))
    views = [bp.Spatial3DView(origin="/" + base, name=title, line_grid=False, background=[19, 28, 42],
             eye_controls=bp.EyeControls3D(kind="Orbital", position=eye, look_target=target, eye_up=[0, 0, 1]))]
    plots = [("speed", "XY command speed" if is_xy else "Command speed", BLUE, 4200 if is_xy else 2100)]
    if not is_xy:
        plots.insert(0, ("sensor", "Input 0.0", AMBER, 1.2))
    for key, name, color, upper in plots:
        path = mode + "/" + key
        rr.log(path, rr.SeriesLines(names=name, colors=color), static=True)
        rr.send_columns(path, indexes=indexes, columns=rr.Scalars.columns(scalars=data[key]))
        views.append(bp.TimeSeriesView(name=name, origin="/" + path, axis_x=bp.TimeAxis(link="LinkToGlobal"),
                     axis_y=bp.ScalarAxis(range=[-0.05 * upper, upper])))
    return bp.Vertical(*views, row_shares=[3, 1] if is_xy else [3, 1, 1.4])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("machine", choices=CASES)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output file")
    rr.init("WMX3 / " + args.machine)
    rr.save(args.output)
    sides = [record(args.machine, args.directory, mode, title) for mode, title in CASES[args.machine].items()]
    rr.send_blueprint(bp.Blueprint(bp.Horizontal(*sides),
        bp.TimePanel(state="expanded", timeline="elapsed", playback_speed=0.05, loop_mode="All"),
        collapse_panels=True))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
