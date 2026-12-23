"""Convert one comparison to a Rerun recording with rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp

CASES = {
    "sync-slave-command": ("slave-startpos", "slave-stop", "slave-phase"),
    "sync-release": ("release-cruise", "release-decel", "release-jog"),
    "sync-start-moving": ("start-idle", "start-moving", "start-gear"),
    "superimpose-stop": ("overlay-full", "overlay-stop-base", "overlay-stop-extra"),
    "same-time-override": ("same-time-plain", "same-time-before", "same-time-after"),
    "override-acceleration": ("override-scurve", "override-mat"),
    "motion-gap": ("gap-app-1", "gap-buffer-1", "gap-poll-1", "gap-app-load-1", "gap-buffer-load-1"),
    "soft-limit": ("limit-dec", "limit-slowdec", "limit-not-homed"),
}
TWO_AXES = {"sync-slave-command", "sync-release", "sync-start-moving", "same-time-override"}
STATES = {0: "Idle", 200: "Pos", 202: "Pos_WaitingForTrigger", 300: "Jog", 500: "Sync",
          501: "Sync_PhaseShift", 502: "Sync_GearShift", 700: "Stop"}
ORANGE, BLUE, PURPLE = [240, 112, 30], [42, 167, 224], [160, 107, 235]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")
    rr.init("WMX3 " + args.case)
    rr.save(args.output)
    axis_x = bp.TimeAxis(link="LinkToGlobal")
    axes = (0, 1) if args.case in TWO_AXES else (0,)
    columns = []
    for name in CASES[args.case]:
        with (args.directory / f"{name}.csv").open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))

        def values(field):
            return np.array([float(row[field]) for row in rows])

        cycles = values("cycle").astype(np.int64)
        period = values("cycle_ms")
        if not np.all(np.diff(cycles) == 1) or not np.all(period == period[0]):
            raise ValueError(f"{name}: expected a continuous, fixed-period log")
        moving = np.flatnonzero(np.abs(values("axis0_velocity")) > 1e-6)
        start = moving[0]
        window = np.arange(max(0, start - 20), min(len(rows), moving[-1] + 40))
        elapsed = (cycles - cycles[start]) * period[0] / 1000

        def indexes(selection):
            return [rr.TimeColumn("since_motion_start", duration=elapsed[selection]),
                    rr.TimeColumn("cycle_counter", sequence=cycles[selection])]

        def series(group, label, data, color):
            path = f"{name}/{group}/{label.replace(' ', '_')}"
            rr.log(path, rr.SeriesLines(names=label, colors=color), static=True)
            rr.send_columns(path, indexes=indexes(window), columns=rr.Scalars.columns(scalars=data[window]))

        def lane(label, texts):
            changes = [i for i in window if i == window[0] or i == window[-1] or texts[i] != texts[i - 1]]
            rr.send_columns(f"{name}/state/{label}", indexes=indexes(changes),
                            columns=rr.StateChange.columns(state=[texts[i] for i in changes]))

        for axis, color in zip(axes, (ORANGE, BLUE)):
            series("position", f"Axis {axis} command", values(f"axis{axis}_command"), color)
            series("speed", f"Axis {axis} velocity", values(f"axis{axis}_velocity"), color)
            lane(f"Axis{axis}", [STATES.get(int(row[f"axis{axis}_detail_op_state"]), row[f"axis{axis}_detail_op_state"])
                                 for row in rows])
        if len(axes) == 1:
            series("position", "Axis 0 feedback", values("axis0_feedback"), BLUE)
        # The lane keeps the last API result until the next call.
        api, current = [], ""
        for row in rows:
            done = [e[len("after "):].replace("=", " -> ") for e in row["event"].split("; ") if e.startswith("after ")]
            if done:
                current = " / ".join(done)
            api.append(current)
        if any(api):
            lane("API", api)
        views = [bp.TimeSeriesView(name=f"{name} | Position", origin=f"/{name}/position", axis_x=axis_x),
                 bp.TimeSeriesView(name=f"{name} | Speed", origin=f"/{name}/speed", axis_x=axis_x)]
        if args.case == "override-acceleration":
            series("acceleration", "Acceleration", np.r_[0, np.diff(values("axis0_velocity"))] / (period[0] / 1000), PURPLE)
            views.append(bp.TimeSeriesView(name=f"{name} | Acceleration", origin=f"/{name}/acceleration", axis_x=axis_x))
        views.append(bp.StateTimelineView(name=f"{name} | State", origin=f"/{name}/state", time_view=axis_x))
        columns.append(bp.Vertical(*views))
    if args.case == "motion-gap":
        layout = bp.Tabs(bp.Horizontal(*columns[:3], name="No load"), bp.Horizontal(*columns[3:], name="One-core load"))
    else:
        layout = bp.Horizontal(*columns)
    rr.send_blueprint(bp.Blueprint(layout, bp.TimePanel(timeline="since_motion_start")))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
