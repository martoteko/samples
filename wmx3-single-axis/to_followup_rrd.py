"""Convert the WMX3 follow-up comparisons with rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp


CASES = {
    "override": ("retarget-close", "retarget-passed"),
    "zigzag": ("zigzag-long", "zigzag-short"),
    "signal": ("signal-app-1", "signal-engine-1"),
    "limit": ("linear-free", "linear-limit"),
    "double-trigger": ("double-arm-ab", "double-arm-ba"),
    "return-stop": ("return-stop-before", "return-stop-after"),
    "append-retry": ("append-retry-early", "append-retry-late"),
    "distance-time-output": ("distance-output-fast", "time-output-fast", "distance-output-slow", "time-output-slow"),
    "armed-return": ("armed-override", "armed-stop"),
    "event-rearm": ("event-once", "event-repeat"),
    "append-capacity": ("append-capacity-low", "append-capacity-high"),
    "single-axis-stop": ("stop-paired-axis", "stop-linear-axis"),
    "trigger-registration": ("register-before", "register-after", "register-return"),
    "delayed-repeat": ("delayed-repeat-short", "delayed-repeat-long"),
    "lookahead-speed-output": ("path-output-normal", "path-output-slow", "path-output-preset"),
    "concurrent-wait": ("wait-race-early", "wait-race-edge", "wait-race-late"),
    "paused-target": ("pause-target-ahead", "pause-target-behind"),
    "empty-buffer": ("path-append-late", "path-append-idle"),
    "wait-reissue": ("completion", "completion-reissue"),
    "path-restart-output": ("path-stop-before", "path-stop-after"),
    "pause": ("pause-cruise", "pause-compare-cruise", "pause-decel", "pause-compare-decel"),
    "append": ("corner-blend", "path-append", "path-append-late"),
    "completion": ("completion",),
    "corner-output": tuple(f"output-{shape}-{i}" for i in range(1, 4) for shape in ("sharp", "rounded")),
}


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
    time = bp.TimeAxis(link="LinkToGlobal")
    columns = []
    for name in CASES[args.case]:
        with (args.directory / f"{name}.csv").open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))

        def values(field):
            return np.array([float(row[field]) for row in rows])

        cycles = values("cycle").astype(np.int64)
        periods = values("cycle_ms")
        if len(cycles) < 2 or not np.all(np.diff(cycles) == 1) or not np.all(periods == periods[0]):
            raise ValueError(f"{name}: expected a continuous, fixed-period log")
        vx = values("velocity")
        start = np.flatnonzero(vx > 0)[0]
        active = np.flatnonzero(values("op_state"))
        window = slice(max(0, start - 12), int(active[-1]) + 32)
        elapsed = (cycles - cycles[start]) * periods[0] / 1000

        def indexes(selection):
            return [rr.TimeColumn("since_motion_start", duration=elapsed[selection]),
                    rr.TimeColumn("cycle_counter", sequence=cycles[selection])]

        def series(group, label, data, color):
            path = f"{name}/{group}/{label.replace(' ', '_')}"
            rr.log(path, rr.SeriesLines(names=label, colors=color), static=True)
            rr.send_columns(path, indexes=indexes(window), columns=rr.Scalars.columns(scalars=data[window]))

        orange, blue, purple = [240, 112, 30], [42, 167, 224], [160, 107, 235]
        xy = args.case in ("zigzag", "limit", "append", "corner-output", "empty-buffer", "path-restart-output", "lookahead-speed-output", "append-capacity", "single-axis-stop", "append-retry", "distance-time-output")
        if xy:
            for field, color in (("feedback", blue), ("command", orange)):
                points = np.column_stack((values(field), -values("axis1_" + field)))
                rr.log(f"{name}/xy/{field}", rr.LineStrips2D([points], colors=color), static=True)
            top = bp.Spatial2DView(name=f"{name} | XY (orange: command, blue: feedback)", origin=f"/{name}/xy",
                                   visual_bounds=bp.VisualBounds2D(x_range=[-40, 2040] if args.case == "zigzag" else [-30, 1030],
                                                                  y_range=[-530, 30]))
            vy = values("axis1_velocity")
            series("speed", "Axis 0", vx, orange)
            series("speed", "Axis 1", vy, blue)
            series("speed", "Vector", np.hypot(vx, vy), purple)
        else:
            series("position", "Command", values("command"), orange)
            series("position", "Feedback", values("feedback"), blue)
            series("speed", "Command velocity", vx, orange)
            if args.case in ("completion", "wait-reissue", "concurrent-wait"):
                series("position", "Axis 1 command", values("axis1_command"), purple)
                series("speed", "Axis 1 velocity", values("axis1_velocity"), purple)
            top = bp.TimeSeriesView(name=f"{name} | Position", origin=f"/{name}/position", axis_x=time)

        lanes = [("op_state", "OpState", {0: "Idle", 1: "Pos", 6: "Stop", 7: "Intpl"})]
        if args.case == "override":
            lanes += [("detail_op_state", "DetailOpState", {0: "Idle", 200: "Pos"}),
                      ("before_override", "BeforeOverride", {0: "", 1: "Before API call"})]
        if args.case == "signal":
            lanes.append(("output_bit", "Output", {0: "Off", 1: "On"}))
        if args.case == "pause":
            marker_fields = ("before_action", "before_resume") if name.startswith(("pause-cruise", "pause-decel")) else ("before_stop", "before_restart")
            lanes += [(marker_fields[0], "BeforeStopAction", {0: "", 1: "Before API call"}),
                      (marker_fields[1], "BeforeResumeAction", {0: "", 1: "Before API call"})]
        if args.case == "append" and name != "corner-blend":
            lanes.append(("before_action", "BeforeAppend", {0: "", 1: "Before API call"}))
        if args.case in ("completion", "wait-reissue", "concurrent-wait"):
            lanes.append(("axis1_op_state", "Axis1OpState", lanes[0][2]))
            lanes.append(("after_wait", "FirstReadAfterWait", {0: "", 1: "Status read"}))
            lanes.extend((prefix + field, prefix + field, {0: "Off", 1: "On"})
                         for prefix in ("", "axis1_") for field in ("inpos", "pos_set", "delayed_pos_set"))
        markers = {0: "", 1: "Status read"}
        if args.case in ("double-trigger", "return-stop", "append-retry"):
            lanes += [("before_probe", "BeforeAPI", markers), ("after_probe", "AfterAPI", markers)]
        if args.case in ("double-trigger", "return-stop"):
            lanes.append(("detail_op_state", "DetailOpState", {0: "Idle", 200: "Pos", 202: "WaitingForTrigger", 700: "Stop"}))
        if args.case == "append-retry":
            lanes += [("before_retry_first", "BeforeRetry1", markers), ("before_retry_second", "BeforeRetry2", markers)]
        if args.case == "distance-time-output":
            lanes.append(("output_bit", "Output", {0: "Off", 1: "On"}))
            onset = np.flatnonzero(values("output_bit"))[0]
            rr.log(f"{name}/xy/output", rr.Points2D([[values("command")[onset], -values("axis1_command")[onset]]],
                                                   colors=purple, labels=["ON"]), static=True)
        if args.case in ("armed-return", "event-rearm", "append-capacity", "single-axis-stop"):
            lanes += [("before_probe", "BeforeAPI", markers), ("after_probe", "AfterAPI", markers)]
        if args.case == "event-rearm":
            lanes.append(("output_bit", "Output", {0: "Off", 1: "On"}))
        if args.case in ("append-capacity", "single-axis-stop"):
            lanes.append(("axis1_op_state", "Axis1OpState", lanes[0][2]))
        if args.case in ("trigger-registration", "delayed-repeat", "lookahead-speed-output", "concurrent-wait"):
            lanes += [("before_probe", "BeforeAPI", markers), ("after_probe", "AfterAPI", markers)]
        if args.case == "concurrent-wait":
            lanes.append(("before_wait", "BeforeWait", markers))
        if args.case == "delayed-repeat":
            lanes += [(key, key, {0: "Off", 1: "On"}) for key in ("pos_set", "delayed_pos_set")]
        if args.case in ("trigger-registration", "lookahead-speed-output"):
            lanes.append(("output_bit", "Output", {0: "Off", 1: "On"}))
        if args.case in ("paused-target", "empty-buffer", "path-restart-output"):
            lanes += [("before_action", "BeforeAction", markers), ("before_resume", "BeforeRestart", markers)]
        if name == "completion-reissue":
            lanes.append(("before_reissue", "BeforeReissue", markers))
        if args.case == "path-restart-output":
            lanes.append(("output_bit", "Output", {0: "Off", 1: "On"}))
        if args.case == "corner-output":
            on = np.flatnonzero(values("output_bit"))
            if len(on) == 0:
                raise ValueError(f"{name}: output never turned on")
            i = on[0]
            point = [[values("command")[i], -values("axis1_command")[i]]]
            rr.log(f"{name}/xy/output", rr.Points2D(point, colors=purple, labels=["ON"]), static=True)
            lanes.append(("output_bit", "Output", {0: "Off", 1: "On"}))
        for field, lane, labels in lanes:
            state = values(field).astype(int)
            changes = np.unique(np.r_[0, np.flatnonzero(np.diff(state)) + 1, len(rows) - 1])
            rr.send_columns(f"{name}/state/{lane}", indexes=indexes(changes),
                            columns=rr.StateChange.columns(state=[labels.get(v, str(v)) for v in state[changes]]))
        columns.append(bp.Vertical(
            top,
            bp.TimeSeriesView(name=f"{name} | Speed", origin=f"/{name}/speed", axis_x=time),
            bp.StateTimelineView(name=f"{name} | State", origin=f"/{name}/state", time_view=time),
        ))
    if args.case == "corner-output":
        layout = bp.Tabs(*(bp.Horizontal(*columns[i:i + 2], name=label)
                           for i, label in zip(range(0, 6, 2), ("First segment 850", "First segment 970", "Second segment 120"))))
    elif args.case == "distance-time-output":
        layout = bp.Tabs(bp.Horizontal(*columns[:2], name="4000"),
                         bp.Horizontal(*columns[2:], name="2000"))
    elif args.case == "pause":
        layout = bp.Tabs(bp.Horizontal(*columns[:2], name="Cruise"),
                         bp.Horizontal(*columns[2:], name="Deceleration"))
    else:
        layout = bp.Horizontal(*columns)
    rr.send_blueprint(bp.Blueprint(layout, bp.TimePanel(timeline="since_motion_start")))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
