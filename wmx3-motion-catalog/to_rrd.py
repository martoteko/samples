"""Combine the CSV files of one comparison into a Rerun recording.

Usage: python to_rrd.py <case> <directory with CSV files> <new RRD file>
       python to_rrd.py --all <directory with CSV files> <output directory>
"""
import csv
import sys
from pathlib import Path

import rerun as rr
import rerun.blueprint as rrb

# case: (modes, extra view) -- each mode becomes one column of the viewer.
CASES = {
    "slowdown-override": (["vdown-acc20k-dec5k", "vdown-acc5k-dec20k"], "acceleration"),
    "acc-override-timing": (["acc-during-ramp", "acc-during-cruise"], "acceleration"),
    "dec-override-braking": (["dec-softer", "dec-harder"], "acceleration"),
    "relative-target-base": (["overridemov-once", "overridemov-twice", "startmov-moving"], None),
    "idle-axis-commands": (["override-idle"], None),
    "paused-speed-override": (["paused-plain", "paused-vel"], None),
    "paused-stop-start": (["paused-stop", "paused-startpos"], None),
    "startpos-while-moving": (["startpos-moving-far", "startpos-moving-back"], "acceleration"),
    "starting-velocity": (["startv-0", "startv-500", "startpos-moving-startv"], None),
    "override-burst": (["override-burst"], None),
    "stop-types": (["stop-normal", "stop-quick", "stop-timed"], None),
    "timed-stop-speed": (["stop-timed-v500", "stop-timed", "stop-timed-v2000"], "acceleration"),
    "repeated-stop": (["stop-again-harder", "stop-again-softer", "stop-again-quick"], None),
    "commands-while-stopping": (["stopping-startpos", "stopping-overridepos"], None),
    "emergency-stop-level": (["estop-final", "estop-level1"], None),
    "servo-off-moving": (["servo-off-moving"], None),
    "tiny-move": (["zero-startpos"], None),
    "moving-average-profile": (["mat-20", "mat-100", "mat-200"], "acceleration"),
    "jog-to-position": (["jog-startpos-ahead", "jog-startpos-behind"], "acceleration"),
    "stop-jog-at-position": (["jogstop-far", "jogstop-near", "jogstop-behind"], "acceleration"),
    "position-to-jog": (["postojog-end0", "postojog-end300"], None),
    "velocity-mode": (["vel-in-position-mode", "vel-in-velocity-mode"], None),
    "same-axis-trigger": (["chain-idle", "chain-remaining50", "chain-remaining200"], None),
    "idle-superimpose-wait": (["superimpose-idle"], None),
    "repeated-superimpose": (["superimpose-twice"], None),
    "simulate-position": (["simulate-trapezoidal", "simulate-fraction", "simulate-scurve", "simulate-mat"], None),
    "remaining-time-trigger": (["trig-remdist", "trig-remdist-slow", "trig-remtime", "trig-remtime-slow"], None),
    "paused-trigger-axis": (["trig-comptime-pause", "trig-compdist-pause"], None),
    "stopped-trigger-axis": (["trig-lead-stopped-dist", "trig-lead-stopped-comp", "trig-idle-lead-dist", "trig-idle-lead-comp"], None),
    "staggered-completion": (["stagger-time-0", "stagger-time-100", "stagger-dist-100"], None),
    "same-time-limits": (["sametime-longer", "sametime-paused"], None),
    "circular-axis-acceleration": (["circle-r200", "circle-r50"], "acceleration"),
    "interpolation-pause": (["linear-pause-axis0", "linear-pause-axis1"], None),
    "interpolated-axis-commands": (["linear-startpos-axis1"], None),
    "linear-override-type": (["linover-smoothing", "linover-blending", "linover-fastblending"], "path"),
    "interpolation-servo-off": (["linear-servo-off", "paired-servo-off"], None),
    "gear-change-moving": (["gearchange-a10000", "gearchange-a2500"], None),
    "sync-phase-mode": (["phase-absolute", "phase-relative", "phase-overlap"], "difference"),
    "sync-slave-servo-off": (["desync-noaction", "desync-dec", "desync-master-off"], None),
    "sync-chain": (["sync-chain", "sync-parallel"], None),
    "sync-combine": (["combine-same", "combine-opposite"], None),
    "ecam-clutch": (["ecam-no-clutch", "ecam-catchup"], None),
    "ecam-type": (["ecam-over-normal", "ecam-over-periodic", "ecam-over-repeat"], None),
    "pvt-velocity": (["pvt-mid1000", "pvt-mid0", "pvt-mid2500", "pt-points"], "acceleration"),
    "buffer-sleep": (["sleep-app", "sleep-buffer", "sleep-app-1ms", "sleep-buffer-1ms"], "output"),
    "buffer-flow": (["flow-true", "flow-false"], "output"),
    "buffer-halt": (["buffer-halt"], None),
    "buffer-stop-on-error": (["buffer-error-continue", "buffer-error-stop"], None),
    "event-reaction": (["evstart-engine", "evstart-app", "evstop-engine", "evstop-app"], None),
    "planned-velocity": (["planned-forward", "planned-return"], None),
}
COLORS = [[31, 119, 180], [255, 127, 14], [44, 160, 44]]


def load(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def record(case, source, output):
    modes, extra = CASES[case]
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    with rr.RecordingStream(f"wmx3-{case}") as stream:
        stream.save(output)
        columns = []
        for mode in modes:
            rows = load(source / f"{mode}.csv")
            axes = sum(k.endswith("_command") for k in rows[0])
            ms = float(rows[0]["cycle_ms"])
            # t = 0 is the first cycle in which any axis is not idle or is moving.
            zero = next((int(r["cycle"]) for r in rows if any(
                r[f"axis{i}_op_state"] != "0" or float(r[f"axis{i}_velocity"]) for i in range(axes))), int(rows[0]["cycle"]))
            if extra == "output" and all(r["axis0_op_state"] == "0" for r in rows):
                zero = int(rows[0]["cycle"])
            for name in ("command", "velocity", "acceleration", "op_state", "detail_op_state"):
                for i in range(axes):
                    stream.log(f"{mode}/{name}/axis{i}", rr.SeriesLines(colors=COLORS[i], names=f"axis{i}"), static=True)
            before = [0.0] * axes
            points = []
            for r in rows:
                stream.set_time("time", duration=(int(r["cycle"]) - zero) * ms / 1000)
                p = [float(r[f"axis{i}_command"]) for i in range(axes)]
                for i in range(axes):
                    v = float(r[f"axis{i}_velocity"])
                    stream.log(f"{mode}/command/axis{i}", rr.Scalars(p[i]))
                    stream.log(f"{mode}/velocity/axis{i}", rr.Scalars(v))
                    stream.log(f"{mode}/op_state/axis{i}", rr.Scalars(float(r[f"axis{i}_op_state"])))
                    stream.log(f"{mode}/detail_op_state/axis{i}", rr.Scalars(float(r[f"axis{i}_detail_op_state"])))
                    if extra == "acceleration":
                        stream.log(f"{mode}/acceleration/axis{i}", rr.Scalars((v - before[i]) / (ms / 1000)))
                    before[i] = v
                if extra == "difference":
                    stream.log(f"{mode}/difference", rr.Scalars(p[1] - p[0]))
                if extra == "output":
                    stream.log(f"{mode}/output", rr.Scalars(float(r["output"])))
                if extra == "path":
                    points.append([p[0], -p[1]])
                if r["event"]:
                    stream.log(f"{mode}/events", rr.TextLog(r["event"]))
            if points:
                stream.log(f"{mode}/path", rr.LineStrips2D([points]), static=True)
            ts = lambda name, title: rrb.TimeSeriesView(origin=f"{mode}/{name}", name=title)
            views = [ts("command", f"{mode}: position"), ts("velocity", "velocity")]
            if extra == "path":
                views.append(rrb.Spatial2DView(origin=f"{mode}/path", name="path (Y up)"))
            elif extra:
                views.append(ts(extra, extra))
            views += [ts("op_state", "op_state"), rrb.TextLogView(origin=f"{mode}/events", name="API calls")]
            shares = [3, 3] + [2] * (len(views) - 4) + [1.5, 1.5]
            columns.append(rrb.Vertical(*views, row_shares=shares))
        stream.send_blueprint(rrb.Blueprint(rrb.Horizontal(*columns), collapse_panels=True))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    if sys.argv[1] == "--all":
        Path(sys.argv[3]).mkdir(parents=True, exist_ok=True)
        for name in CASES:
            record(name, Path(sys.argv[2]), Path(sys.argv[3]) / f"{name}.rrd")
    else:
        record(sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]))
