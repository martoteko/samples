"""Replay the pick-and-place device from its CSV files in 3D with rerun-sdk 0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp

# One tab per comparison, and one column per scenario.
RECORDINGS = {
    "homing": {
        "Which axis first": {"home-together": "A   X and Z together", "home-z-first": "B   Z first, then X"},
        "Broken Z home switch": {"home-z-broken-no-limit": "No limit on the way back", "home-z-broken": "20 mm limit on the way back"},
    },
}
LIGHT, STEEL, DARK = (235, 240, 248), (135, 157, 180), (50, 79, 112)
BLUE, AMBER, RED = (38, 173, 223), (255, 134, 35), (240, 62, 62)

# Places on the machine in mm. Z is 0 at the top.
PICK, PLACE = 100, 300          # Centers of the two trays
TRAY, WALL = 35, 10             # Inner half width, and thickness of a wall
WALL_TOP, PART_TOP, FLOOR = -50, -80, -90
NOZZLE = 5                      # Half width


def load(path):
    with path.open(encoding="utf-8", newline="") as file:
        rows = list(csv.DictReader(file))
    data = {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}
    cycles = data["cycle"].astype(int)
    if not np.all(data["cycle_ms"] == 1) or not np.all(np.diff(cycles) == 1):
        raise ValueError(f"{path}: expected contiguous 1 ms samples")
    moving = np.flatnonzero((data["x_velocity"] != 0) | (data["z_velocity"] != 0))
    start = moving[0] - 1  # The last cycle before the first axis moves
    first, last = max(0, start - 20), min(len(rows), moving[-1] + 400)
    return {key: values[first:last] for key, values in data.items()}, cycles[first:last], cycles[first:last] - cycles[start]


def touching(x, z):
    """The nozzle overlaps a tray wall, or it is below the top of the part."""
    wall = np.zeros(len(x), bool)
    for center in (PICK, PLACE):
        for side in (-1, 1):
            wall |= np.abs(x - (center + side * (TRAY + WALL / 2))) <= WALL / 2 + NOZZLE
    return (wall & (z < WALL_TOP)) | ((np.abs(x - PLACE) < TRAY) & (z < PART_TOP))


def boxes(path, parts):
    centers, sizes, colors = zip(*parts)
    rr.log(path, rr.Boxes3D(centers=centers, sizes=sizes, colors=colors, fill_mode="Solid"), static=True)


def machine(base):
    frame = [((200, 20, FLOOR - 16), (480, 150, 12), DARK), ((200, 62, 62), (460, 22, 26), STEEL), ((200, 50, 62), (460, 4, 8), LIGHT)]
    for x in (-22, 422):
        frame.append(((x, 62, -20), (16, 22, 176), DARK))
    boxes(base + "/frame", frame)
    for name, center in (("pick", PICK), ("place", PLACE)):
        height, middle = WALL_TOP - FLOOR, (WALL_TOP + FLOOR) / 2
        tray = [((center, 0, FLOOR - 5), (2 * (TRAY + WALL), 2 * (TRAY + WALL), 10), STEEL)]
        for side in (-1, 1):
            tray.append(((center + side * (TRAY + WALL / 2), 0, middle), (WALL, 2 * (TRAY + WALL), height), STEEL))
        tray.append(((center, TRAY + WALL / 2, middle), (2 * TRAY, WALL, height), STEEL))  # The front is open so the nozzle stays visible.
        boxes(base + "/tray_" + name, tray)
    boxes(base + "/part", [((PLACE, 0, (PART_TOP + FLOOR) / 2), (44, 44, PART_TOP - FLOOR), AMBER)])
    boxes(base + "/x/carriage", [((0, 40, 62), (54, 18, 60), BLUE)])
    boxes(base + "/x/z/ram", [((0, 22, 72), (26, 14, 110), LIGHT), ((0, 6, 24), (30, 30, 12), DARK)])


def record(directory, mode, title):
    data, cycles, ms = load(directory / (mode + ".csv"))
    x, z = data["x_place"], data["z_place"]
    indexes = [rr.TimeColumn("elapsed", duration=ms / 1000), rr.TimeColumn("cycle_counter", sequence=cycles)]
    base = mode + "/machine"
    rr.log(base, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    machine(base)
    zero = np.zeros(len(ms))
    for path, shift in ((base + "/x", [x, zero, zero]), (base + "/x/z", [zero, zero, z])):
        rr.send_columns(path, indexes=indexes, columns=rr.Transform3D.columns(translation=np.column_stack(shift)))
    hit = touching(x, z)
    for i in np.flatnonzero(np.diff(hit, prepend=not hit[0])):
        rr.set_time("elapsed", duration=int(ms[i]) / 1000)
        rr.set_time("cycle_counter", sequence=int(cycles[i]))
        rr.log(base + "/x/z/nozzle", rr.Boxes3D(centers=[[0, 0, 9]], sizes=[[2 * NOZZLE, 2 * NOZZLE, 18]],
                                               colors=RED if hit[i] else BLUE, fill_mode="Solid"))
    rr.reset_time()

    plots = [("z", "Nozzle height Z (mm)", [-105, 15], [("nozzle", z, BLUE), ("wall_top", zero + WALL_TOP, AMBER)]),
             ("x", "X (mm)", [-20, 320], [("nozzle", x, BLUE)])]
    views = [bp.Spatial3DView(origin="/" + base, name=title, line_grid=False, background=[19, 28, 42],
             eye_controls=bp.EyeControls3D(kind="Orbital", position=[200, -470, 165], look_target=[200, 20, -22], eye_up=[0, 0, 1]))]
    for key, name, limits, lines in plots:
        for line, values, color in lines:
            path = f"{mode}/{key}/{line}"
            rr.log(path, rr.SeriesLines(names=line.replace("_", " "), colors=color), static=True)
            rr.send_columns(path, indexes=indexes, columns=rr.Scalars.columns(scalars=values))
        views.append(bp.TimeSeriesView(name=name, origin=f"/{mode}/{key}", axis_x=bp.TimeAxis(link="LinkToGlobal"), axis_y=bp.ScalarAxis(range=limits),
                                       plot_legend=bp.PlotLegend(corner="LeftTop" if key == "z" else "LeftBottom")))
    runs = np.flatnonzero(hit)
    print(f"{mode}: last move at {np.flatnonzero((data['x_velocity'] != 0) | (data['z_velocity'] != 0))[-1] + 1 + ms[0]} ms, "
          f"Z {z.min():.2f} to {z.max():.2f}, overlap " + (f"{ms[runs[0]]} to {ms[runs[-1]]} ms" if len(runs) else "none"))
    return bp.Vertical(*views, row_shares=[3, 1.2, 1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", choices=RECORDINGS)
    parser.add_argument("directory", type=Path, help="Directory with the CSV files")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output file")
    rr.init("WMX3 / pick and place / " + args.recording)
    rr.save(args.output)
    tabs = [bp.Horizontal(*[record(args.directory, mode, title) for mode, title in cases.items()], name=name)
            for name, cases in RECORDINGS[args.recording].items()]
    rr.send_blueprint(bp.Blueprint(bp.Tabs(*tabs, active_tab=0),
        bp.TimePanel(state="expanded", timeline="elapsed", playback_speed=1, loop_mode="All"), collapse_panels=True))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
