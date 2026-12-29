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
# "cycles P" plots the velocity cycle by cycle, with a close-up of the 20 ms around the first cycle at position P.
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
    "overtravel-mode": (["overtravel-close-disabled", "overtravel-close-changedec", "overtravel-close-changevel"], "acceleration"),
    "overtravel-behind": (["overtravel-behind-disabled", "overtravel-behind-changedec", "overtravel-behind-changevel"], "acceleration"),
    "end-velocity-next": (["endvel-no-next", "endvel-next-early", "endvel-next-late"], "acceleration"),
    "scurve-jerk-limited": (["shape-long-trapezoidal", "shape-long-scurve-avg10000", "shape-long-scurve-avg5000", "shape-long-jerklimited"], "acceleration"),
    "scurve-short-move": (["shape-short-trapezoidal", "shape-short-scurve-avg10000", "shape-short-scurve-avg5000", "shape-short-jerklimited"], "acceleration"),
    "two-velocity-distance": (["twovel-1000", "twovel-100", "twovel-20", "twovel-5"], "acceleration"),
    "time-acceleration-override": (["timeacc-to-600", "timeacc-to-2000", "timeacc-to-250", "timeacc-short"], "acceleration"),
    "cycle-time-independent": (["fraction-trapezoidal", "fraction-cti", "fraction-trapezoidal-long", "fraction-cti-long"], "acceleration"),
    "split-soft-limits": (["softsplit-positive-dec", "softsplit-negative-slowdec", "softsplit-negative-servooff"], None),
    "set-position-moving": (["setpos-moving", "setpos-paused", "setpos-idle", "setpos-slave"], None),
    "set-position-soft-limit": (["presetlimit-0", "presetlimit-300", "presetlimit-700"], None),
    "single-turn-direction": (["turn-350to10", "turn-350to10-linear", "turn-180to0", "turn-10to370"], None),
    "single-turn-half-turn": (["turn-0to179", "turn-0to180", "turn-0to181", "turn-180to0"], None),
    "single-turn-jog-stop": (["turnjog-350", "turnjog-205", "turnjog-100", "turnjog-810"], None),
    "gear-ratio-change": (["gear-idle", "gear-moving"], None),
    "axis-polarity-limits": (["polarity-soft", "polarity-ls-positive", "polarity-ls-negative", "polarity-ls-swapped"], None),
    "stop-during-homing": (["homing-stop-search", "homing-stop-shift"], None),
    "home-position-timing": (["homing-shift0", "homing-shift100", "homing-current"], None),
    "backlash-reversal": (["backlash-step", "backlash-slope"], None),
    "pitch-error-moving": (["pitch-instant", "pitch-catchup", "pitch-prevent", "pitch-prevent-stopped"], None),
    "spline-timing": (["spline-total-time", "spline-point-time", "spline-vel-limit", "spline-vel-limit-300"], "path"),
    "spline-point-count": (["spline-circle-4", "spline-circle-8", "spline-circle-32"], "acceleration"),
    "spline-basis-points": (["spline-total-time", "spline-basis"], "path"),
    "helical-profile-type": (["helix-helical", "helix-circular", "helix-linear"], None),
    "circular-override-type": (["arc-after-idle", "arc-override-fast", "arc-override-blend"], "path"),
    "circular-end-mismatch": (["arc-end-match", "arc-end-off", "arc-end-side", "arc-radius-small"], "path"),
    "linear-profile-calc-mode": (["linecalc-limit", "linecalc-slowest", "linecalc-farthest"], "acceleration"),
    "path-velocity-multiplier": (["pathmult-zero", "pathmult-resume", "pathmult-range"], None),
    "path-rotation-corner": (["pathrot-default", "pathrot-ignore", "pathrot-smooth"], "path"),
    "output-bit-mask": (["outmask-write"], "output"),
    "sync-group-rejoin": (["rejoin-normal", "rejoin-catchup", "rejoin-toofar"], "difference"),
    "sync-group-servo-off": (["group-off-noaction", "group-off-dec", "group-off-linked"], None),
    "sync-gear-zero": (["gearlow-zero", "gearlow-tiny", "gearlow-negative"], None),
    "ecam-reverse": (["camreverse-normal", "camreverse-periodic", "camreverse-repeat"], None),
    "ecam-stop-moving": (["camleave-stopecam", "camleave-stop", "camleave-quickstop"], None),
    "ecam-second-cam": (["campair-together", "campair-late", "campair-late-catchup"], "difference"),
    "ecam-point-count": (["campoints-9", "campoints-41", "campoints-401"], "acceleration"),
    "cyclic-buffer-refill": (["refill-intime", "refill-late", "refill-late-maxacc"], "acceleration"),
    "cyclic-buffer-abort": (["cyclicquit-abort", "cyclicquit-quickstop", "cyclicquit-stop"], "acceleration"),
    "touch-probe-latch": (["probe-v1000", "probe-v2000", "probe-v5000"], "output"),
    "touch-probe-reenable": (["probe-reenable-control", "probe-reenable-toggle"], "input"),
    "touch-probe-arm": (["probe-arm-low", "probe-arm-high", "probe-arm-reedge"], "input"),
    "touch-probe-mode": (["probe-first", "probe-last", "probe-first-read"], "output"),
    "pso-pulse-width": (["pso-width-0", "pso-width-3", "pso-width-8"], "output"),
    "pso-speed": (["pso-v2000", "pso-v9000", "pso-v20000"], "output"),
    "pso-return": (["pso-return-700", "pso-return-500"], "output"),
    "event-options": (["evopt-none", "evopt-disable", "evopt-single"], None),
    "event-order": (["evid-plus1-minus2", "evid-plus2-minus1", "evid-plus2-minus1-late"], None),
    "event-retry": (["evchain-stop", "evchain-return"], None),
    "trigger-events-logic": (["trigev-or", "trigev-and", "trigev-and-first", "trigev-and-missed"], None),
    "buffer-rewind-running": (["rewind-block0", "rewind-block2", "rewind-halted"], None),
    "buffer-auto-rewind": (["loop-auto", "loop-flat", "loop-app"], None),
    "buffer-two-channels": (["twobuf-tie", "twobuf-late"], None),
    "buffer-wait-deceleration": (["bufwait-idle", "bufwait-dec", "bufwait-dec-slowed"], None),
    "slowdown-factor": (["slowfactor-1", "slowfactor-2", "slowfactor-4"], "cycles 300"),
    "slowdown-factor-change": (["slowfactor-change", "slowfactor-overridevel"], "cycles 300"),
    "slowdown-factor-stop": (["slowfactor-stop-1", "slowfactor-stop-2-wait0", "slowfactor-stop-2-wait1", "slowfactor-stop-4-wait1"], "cycles 500"),
    "homing-switch-on": (["homedog-hs-from-off", "homedog-hs-from-on", "homedog-hsoff-from-off", "homedog-hsoff-from-on"], None),
    "user-memory-stop-bit": (["stopbit-event-1", "stopbit-app-1", "stopbit-preset", "stopbit-guard"], None),
    "vt-at-end": (["vt-return", "vt-return-zero", "at-left", "at-balanced"], None),
    "jerk-ratio-time": (["jratio-0", "jratio-50", "jratio-100", "jratio-50-acc7500"], "acceleration"),
    "sine-profile": (["sine-trapezoidal", "sine-sine", "sine-scurve-avg5000"], "acceleration"),
    "slowdown-time-trigger": (["slowtrig-comptime-1", "slowtrig-comptime-2", "slowtrig-remtime-1", "slowtrig-remtime-2"], None),
    "wait-homing-result": (["homewait-done", "homewait-stopped", "homewait-error"], None),
    "wait-move-zero": (["movewait-done", "movewait-stop", "movewait-estop", "movewait-late-on"], None),
    "wait-move-error": (["movewait-servooff", "movewait-alarm", "movewait-limit"], None),
    "trigger-target-change": (["trigtarget-dist-1000", "trigtarget-dist-1500", "trigtarget-dist-600", "trigtarget-time-1500", "trigtarget-time-600"], None),
    "slowdown-buffer-sleep": (["slowsleep-1", "slowsleep-2"], None),
    "acceleration-time-shape": (["acctime-trapezoid", "acctime-parabolic", "acctime-sine", "acctime-scurve"], "acceleration"),
    "two-close-corners": (["twocorner-30-30", "twocorner-50-50", "twocorner-80-80", "twocorner-20-80"], "path"),
    "pause-planned-velocity": (["planpause-plain", "planpause-before", "planpause-across", "planpause-restore"], None),
    "long-pvt-points": (["pvtlong-additional", "pvtlong-split"], "cycles 718"),
    "homing-limit-on": (["homelimit-from-0", "homelimit-from-350", "homelimit-from-450", "homelimit-from-450-max100"], None),
    "gantry-home-switches": (["gantry-same", "gantry-each", "gantry-master-only", "gantry-retain"], "difference"),
    "lookahead-sample-distance": (["sampledist-0", "sampledist-100", "sampledist-20", "sampledist-5"], "acceleration"),
    "ecam-single-turn": (["camturn-linear", "camturn-single", "camturn-single-middle"], None),
    "near-external-limit": (["twolimit-v800", "twolimit-v1500", "twolimit-v1500-near", "twolimit-v1500-external"], "acceleration"),
    "recorded-target": (["dynbuf-startpos", "dynbuf-none", "dynbuf-before", "dynbuf-after"], None),
    "two-axis-wait-error": (["wait2-done", "wait2-servooff", "wait2-servooff-axis1", "wait2-servooff-axis1-first"], None),
    "line-to-arc": (["linearc-wait", "linearc-buffer", "linearc-path", "linearc-path-v500"], "path"),
    "homing-z-pulse": (["homez-hs-200", "homez-hs-206", "homez-z-200", "homez-z-206", "homez-z-228", "homez-z-232"], None),
    "home-shift-position": (["homeshift-none", "homeshift-shift50", "homeshift-position50", "homeshift-both"], None),
    "servo-off-home-done": (["homekeep-keep", "homekeep-clear"], None),
    "arc-radius-sign": (["arcradius-cw", "arcradius-ccw", "arcradius-cw-minus", "arcradius-ccw-minus"], "path"),
    "full-circle": (["fullcircle-center-end", "fullcircle-center-near", "fullcircle-center-over", "fullcircle-length"], "path"),
    "velocity-to-position": (["veltopos-stop", "veltopos-direct", "veltopos-near"], "acceleration"),
    "jog-run-time": (["jogtime-300", "jogtime-300-acc200", "jogtime-50", "jogtime-stop"], None),
    "override-velocity-zero": (["ovzero-pos-zero", "ovzero-pos-negative", "ovzero-jog-zero", "ovzero-jog-negative", "ovzero-vel-zero", "ovzero-vel-negative"], None),
    "same-duration-moves": (["equaltime-trapezoidal-50", "equaltime-trapezoidal-800", "equaltime-parabolic-50", "equaltime-parabolic-200", "equaltime-parabolic-800", "equaltime-parabolic-800-jerk1"], "acceleration"),
    "constant-deceleration": (["constdec-trapezoidal-800", "constdec-v0-800", "constdec-v400-800", "constdec-v600-800", "constdec-trapezoidal-1800", "constdec-v0-1800"], "acceleration"),
    "profile-braking-distance": (["brake-stop-trapezoidal", "brake-stop-scurve", "brake-stop-jerklimited", "brake-near-trapezoidal", "brake-near-scurve", "brake-near-jerklimited"], "acceleration"),
    "softer-deceleration-time": (["asym-equal-50", "asym-softdec-50", "asym-balanced-50", "asym-equal-400", "asym-softdec-400", "asym-balanced-400"], "acceleration"),
    "homing-limit-switch-only": (["lshome-basic", "lshome-none", "lshome-shift", "lshome-from-on", "lshome-near-dec", "lshome-near-none"], None),
    "homing-two-stage-speed": (["hshs-hs-100", "hshs-hs-1000", "hshs-hshs-50", "hshs-hshs-200"], None),
    "homing-two-axes-failure": (["twohome-both", "twohome-early", "twohome-late"], None),
    "homing-disables-compensation": (["comphome-pitch", "comphome-pitch-again", "comphome-backlash", "comphome-grid"], None),
    "pitch-error-2d-outside-grid": (["grid2d-drop0", "grid2d-drop100"], "path"),
    "arc-through-point": (["arcthru-true", "arcthru-off90", "arcthru-off45", "arcthru-off5", "arcthru-swapped"], "path"),
    "pvt-group-stop": (["pvtgroup-separate", "pvtgroup-group", "pvtgroup-off-separate", "pvtgroup-off-group", "pvtgroup-stop-separate", "pvtgroup-stop-group"], "path"),
    "path-segment-speed": (["pathseg-end0", "pathseg-end300", "pathseg-end1000", "pathseg-const"], None),
    "rotation-center-range": (["rotcenter-off", "rotcenter-corner", "rotcenter-middle", "rotcenter-start", "rotcenter-far"], "path"),
    "path-stop-resume": (["pathresume-continue", "pathresume-back", "pathresume-point", "pathresume-returned", "pathresume-moved"], "path"),
    "start-one-cycle-apart": (["startrow-buffer", "startrow-buffer-nowait", "startrow-array", "startrow-app", "startrow-override", "startrow-override-nowait"], None),
    "remaining-time-event-idle": (["remevent-default", "remevent-noidle", "remevent-moving", "remevent-once", "remevent-once-noidle"], "output"),
    "output-window-overlap": (["samebit-windows", "samebit-merged", "samebit-on-last", "samebit-off-last"], "output"),
    "buffer-wait-timeout": (["waitlimit-none", "waitlimit-arrives", "waitlimit-late", "waitlimit-again", "waitlimit-again-kept"], "output"),
    "homing-synced-master": (["synchome-home", "synchome-home-keep", "synchome-setpos"], "difference"),
    "jog-reverse-direct": (["revjog-direct", "revjog-stop", "revjog-dec2500", "revjog-stop-dec2500", "revjog-acc2500", "revjog-velocity"], None),
    "linear-override-two-axes": (["linsub-fastblending", "linsub-smoothing", "linsub-blending", "linsub-all"], None),
    "linear-join-moving-axis": (["linjoin-pos", "linjoin-jog", "linjoin-stop", "linjoin-linear"], "path"),
    "sync-rewrite-slave-position": (["slavepos-default", "slavepos-match", "slavepos-released"], "difference"),
    "spline-short-step": (["splinestep-none", "splinestep-middle", "splinestep-near", "splinestep-gradual", "splinestep-even"], "path"),
    "output-fixed-time": (["pulse100-timed-1000", "pulse100-timed-4000", "pulse100-timed-near", "pulse100-window-1000", "pulse100-window-4000", "pulse100-window-near"], "output"),
    # The experiments with a motor model have more columns: the plots show the feedback on top of the command.
    "torque-mode-stop": (["trqstop-stoptrq", "trqstop-wrong", "trqstop-vel0", "trqstop-vel0-dec2500", "trqstop-vel0-coarse"], "torque"),
    "pso-command-feedback": (["psolag-1000", "psolag-2000", "psolag-3000", "psolag-3000-fast"], "output"),
    "closed-loop-offset": (["cloop-p005", "cloop-p02", "cloop-p005-i02", "cloop-p005-offset", "cloop-load-offset", "cloop-load-i02"], "torque"),
}
# Extra columns of a motor model: the plot, the entity and the column.
MOTOR = (("command", "feedback", "axis0_feedback"), ("velocity", "actual_velocity", "axis0_actual_velocity"),
         ("torque", "torque", "axis0_torque"), ("torque", "actual_torque", "axis0_actual_torque"))
# Cases whose recording leaves out the move to the starting position.
FROM_START = {"single-turn-half-turn", "ecam-single-turn", "homing-limit-on"}
# Cases whose paths are all drawn at the same scale: (x range, y range) with the Y axis pointing down.
PATH_RANGE = {"arc-radius-sign": ((-90, 390), (-350, 350)), "full-circle": ((-20, 420), (-220, 220)),
              "arc-through-point": ((-20, 420), (-220, 220)), "pvt-group-stop": ((-20, 420), (-220, 220)),
              "rotation-center-range": ((-850, 850), (-450, 850)), "spline-short-step": ((-30, 1080), (-250, 200)),
              "linear-join-moving-axis": ((-50, 1050), (-550, 50))}
COLORS = [[31, 119, 180], [255, 127, 14], [44, 160, 44]]


def load(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def record(case, source, output):
    modes, extra = CASES[case]
    close_up = None
    if extra and extra.startswith("cycles "):
        close_up, extra = float(extra.split()[1]), None
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    with rr.RecordingStream(f"wmx3-{case}") as stream:
        stream.save(output)
        columns = []
        notes = []
        tables = []
        for mode in modes:
            rows = load(source / f"{mode}.csv")
            if case in FROM_START:
                start = next(i for i, row in enumerate(rows) if "read start" in row["event"])
                rows = rows[start:]
            motor = "axis0_torque" in rows[0]
            if motor:  # Leave out the cycles in which the motor model is connected.
                rows = rows[next(i for i, row in enumerate(rows) if row["event"]) - 10:]
            notes.append(f"- {mode}.csv, {rows[0]['cycle_ms']} ms per cycle, "
                         f"cycles {rows[0]['cycle']}–{rows[-1]['cycle']}, {len(rows)} rows")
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
            if motor:
                for plot, name, _ in MOTOR:
                    stream.log(f"{mode}/{name}/axis0", rr.SeriesLines(
                        colors=COLORS[0] if name == plot else COLORS[1], names=name.replace("_", " ")), static=True)
            if close_up is not None:
                # The viewer averages dense series by default, which would hide a velocity that alternates every cycle.
                for i in range(axes):
                    stream.log(f"{mode}/velocity/axis{i}", rr.SeriesLines(
                        colors=COLORS[i], names=f"axis{i}", aggregation_policy="Off", interpolation_mode="StepAfter"), static=True)
                middle = next(int(r["cycle"]) for r in rows if float(r["axis0_command"]) >= close_up) - zero
            pulse_width = case == "pso-pulse-width"
            if pulse_width:
                stream.log(f"{mode}/output", rr.SeriesLines(
                    names="output 0.0", aggregation_policy="Off", interpolation_mode="StepAfter"), static=True)
                first = next(int(r["cycle"]) for r in rows if int(r["output"]) & 1) - zero
            before = [0.0] * axes
            points = []
            for r in rows:
                stream.set_time("time", duration=(int(r["cycle"]) - zero) * ms / 1000)
                stream.set_time("cycle_counter", sequence=int(r["cycle"]))
                if extra == "input":
                    stream.log(f"{mode}/input", rr.Scalars(int(r["input"])))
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
                if motor:
                    for _, name, column in MOTOR:
                        stream.log(f"{mode}/{name}/axis0", rr.Scalars(float(r[column])))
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
            def ts(name, title):
                names = [n for plot, n, _ in MOTOR if plot == name] if motor else []
                if not names:
                    return rrb.TimeSeriesView(origin=f"{mode}/{name}", name=title)
                return rrb.TimeSeriesView(origin=f"/{mode}", name=title, contents=[f"/{mode}/{n}/**" for n in dict.fromkeys([name, *names])])
            if case == "single-turn-half-turn":
                views = [
                    rrb.TimeSeriesView(origin=f"{mode}/command", name=f"{mode}: position",
                                       axis_y=rrb.ScalarAxis(range=[-10, 370])),
                    rrb.TimeSeriesView(origin=f"{mode}/velocity", name="velocity",
                                       axis_y=rrb.ScalarAxis(range=[-220, 220])),
                ]
            else:
                views = [ts("command", f"{mode}: position"), ts("velocity", "velocity")]
            if extra == "path":
                bounds = PATH_RANGE.get(case)
                views.append(rrb.Spatial2DView(
                    origin=f"{mode}/path", name="path (Y up)",
                    visual_bounds=rrb.VisualBounds2D(x_range=bounds[0], y_range=bounds[1]) if bounds else None))
            elif pulse_width:
                around = [rr.TimeRangeBoundary.absolute(seconds=(first + d) * ms / 1000) for d in (-5, 25)]
                views.append(rrb.TimeSeriesView(origin=f"{mode}/output", name="output 0.0, 30 ms close-up",
                                                axis_x=rrb.TimeAxis(view_range=rr.TimeRange(*around))))
            elif extra:
                views.append(ts(extra, extra))
            if close_up is not None:
                around = [rr.TimeRangeBoundary.absolute(seconds=(middle + d) * ms / 1000) for d in (-10, 10)]
                views.append(rrb.TimeSeriesView(origin=f"{mode}/velocity", name=f"velocity, 20 ms around position {close_up:g}",
                                                axis_x=rrb.TimeAxis(view_range=rr.TimeRange(*around))))
            views += [ts("op_state", "op_state"), rrb.TextLogView(origin=f"{mode}/events", name="API calls")]
            shares = [3, 3] + [2] * (len(views) - 4) + [1.5, 1.5]
            columns.append(rrb.Vertical(*views, row_shares=shares))
            # Only the values and API calls. The colors and names of the plots would hide them.
            signals = [f"{name}/axis{i}" for name in ("command", "velocity", "acceleration", "op_state", "detail_op_state")
                       if name != "acceleration" or extra == "acceleration" for i in range(axes)]
            signals += [extra] if extra in ("input", "difference", "output") else []
            signals += [f"{name}/axis0" for _, name, _ in MOTOR] if motor else []
            tables.append(rrb.DataframeView(origin=f"/{mode}", name=mode, query=rrb.archetypes.DataframeQuery(
                timeline="cycle_counter", auto_scroll=True,
                select=["cycle_counter", *(f"/{mode}/{signal}:Scalars:scalars" for signal in signals), f"/{mode}/events:TextLog:text"])))
        stream.log("info", rr.TextDocument("# Measurements\n\n" + "\n".join(notes),
                                            media_type="text/markdown"), static=True)
        tables.append(rrb.TextDocumentView(origin="/info", name="Measurements"))
        layout = rrb.Tabs(rrb.Horizontal(*columns, name="Signals"), *tables, active_tab=0)
        stream.send_blueprint(rrb.Blueprint(layout, rrb.TimePanel(timeline="time", state="collapsed"), collapse_panels=True))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    if sys.argv[1] == "--all":
        Path(sys.argv[3]).mkdir(parents=True, exist_ok=True)
        for name in CASES:
            record(name, Path(sys.argv[2]), Path(sys.argv[3]) / f"{name}.rrd")
    else:
        record(sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]))
