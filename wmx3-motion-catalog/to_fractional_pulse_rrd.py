"""Record the overlapping command trajectories for the two end-velocity settings."""
import argparse
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from to_rrd import load

DT = 0.001
TICKS = np.arange(-2, 25)
SIGNALS = (
    ("position", "Command position [position units]"),
    ("velocity", "Command velocity [position units/s]"),
    ("acceleration", "Command acceleration [position units/s²]"),
    ("jerk", "Command jerk [position units/s³]"),
)
MODES = (
    ("fraction-trapezoidal", "Trapezoidal", [66, 133, 244]),
    ("fraction-cti", "CycleTimeIndependentTrapezoidal", [237, 129, 52]),
    ("fraction-sampled", "Sampled CyclicBuffer", [32, 179, 132]),
)


def command_signals(path):
    rows = load(path)
    origin = next(i for i, row in enumerate(rows) if float(row["axis0_command"]) > 0) - 1
    window = rows[origin + TICKS[0] : origin + TICKS[-1] + 1]
    cycles = np.array([int(row["cycle"]) for row in window])
    np.testing.assert_array_equal(cycles - int(rows[origin]["cycle"]), TICKS)
    if any(float(row["cycle_ms"]) != 1 for row in window):
        raise ValueError(f"{path}: expected a 1 ms command period")

    p = np.array([float(row["axis0_command"]) for row in window])
    v = np.array([float(row["axis0_velocity"]) for row in window])
    np.testing.assert_allclose(np.diff(p) / DT, v[1:], atol=1e-7, rtol=0)
    a = np.diff(v, prepend=v[0]) / DT
    j = np.diff(a, prepend=a[0]) / DT
    return cycles, (p, v, a, j)


def waveform_tab(title, group, start, end, link):
    window = rr.TimeRange(rr.TimeRangeBoundary.absolute(seconds=start * DT),
                          rr.TimeRangeBoundary.absolute(seconds=end * DT))
    ranges = (
        ([-0.5, 10.5], [-25, 825], [-120000, 120000], [-8e7, 8e7])
        if group == "end0" else
        ([6.5, 10.2] if start > 0 else [-0.5, 10.5], [-25, 825], [-380000, 120000], [-4e8, 4e8])
    )
    return rrb.Vertical(*(
        rrb.TimeSeriesView(origin=f"/{group}/{signal}", name=label,
                           axis_x=rrb.TimeAxis(link=link, view_range=window),
                           axis_y=rrb.ScalarAxis(range=bounds),
                           plot_legend=rrb.PlotLegend(visible=signal == "position"))
        for (signal, label), bounds in zip(SIGNALS, ranges)
    ), name=title)


def record(logs, output):
    cases = (("End velocity 0", "end0", "", 21), ("End velocity 300", "end300", "-end300", 19))
    tabs = [
        waveform_tab(title, group, -2, 24, rrb.components.LinkAxis.LinkToGlobal)
        for title, group, _, _ in cases
    ]
    tabs.append(waveform_tab("End velocity 300 · close-up", "end300", 15, 22,
                             rrb.components.LinkAxis.Independent))
    tabs.append(rrb.TextDocumentView(origin="/measurements", name="Measurements"))
    blueprint = rrb.Blueprint(rrb.Tabs(*tabs, active_tab=0),
                              rrb.TimePanel(timeline="time", state="collapsed"), collapse_panels=True)

    with rr.RecordingStream("WMX3 · Fractional pulses") as stream:
        stream.save(output, default_blueprint=blueprint)
        notes = [
            "# WMX3 3.7.0.0 Simulation",
            "Target position 10, requested speed 777, acceleration and deceleration 100,000, command period 1 ms.",
            "Time zero is the sample immediately before the first positive command position. "
            "The recorded command velocity is the displacement in the preceding cycle divided by 1 ms. "
            "Acceleration and jerk are backward differences taken at the same period. "
            "The traces for end velocity 300 end at position 10 without a following move.",
        ]
        for title, group, suffix, arrival in cases:
            readings = [command_signals(logs / f"{key}{suffix}.csv") for key, _, _ in MODES]
            for cti, sampled in zip(readings[1][1], readings[2][1]):
                np.testing.assert_allclose(cti, sampled, atol=1e-4, rtol=1e-10)
            notes.append(f"## {title}")
            for (key, name, color), (cycles, values) in zip(MODES, readings):
                position, velocity, acceleration, jerk = values
                first_target = int(TICKS[np.flatnonzero(np.isclose(position, 10, atol=1e-9, rtol=0))[0]])
                if first_target != arrival:
                    raise ValueError(f"{key}{suffix}: expected arrival at {arrival} ms, got {first_target} ms")
                arrival_speed = velocity[TICKS == first_target][0]
                notes.append(f"- {name} ({key}{suffix}.csv), peak speed {max(velocity):.5f}, "
                             f"arrival speed averaged over one cycle {arrival_speed:.5f}, "
                             f"peak absolute jerk {max(abs(jerk)):.3f}.")
                indexes = [rr.TimeColumn("time", duration=TICKS * DT),
                           rr.TimeColumn("cycle_counter", sequence=cycles)]
                for (signal, _), data in zip(SIGNALS, values):
                    path = f"/{group}/{signal}/{key}"
                    style = (rr.SeriesPoints(names=name, colors=color, markers="Circle", marker_sizes=4)
                             if key == "fraction-sampled" else
                             rr.SeriesLines(names=name, colors=color, aggregation_policy="Off",
                                            interpolation_mode="Linear" if signal == "position" else "StepBefore"))
                    stream.log(path, style, static=True, strict=True)
                    stream.send_columns(path, indexes=indexes, columns=rr.Scalars.columns(scalars=data), strict=True)
        stream.log("/measurements", rr.TextDocument("\n\n".join(notes), media_type="text/markdown"), static=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error(f"Output already exists: {args.output}")
    record(args.logs, args.output)
