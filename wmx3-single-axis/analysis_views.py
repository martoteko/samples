"""Shared views for the single-axis and XY recordings."""
import numpy as np
import rerun as rr
import rerun.blueprint as bp


def log_positions(mode, xy, window, indexes):
    # Keep both dots visible when command and feedback coincide.
    for field, color, radius in (("feedback", [42, 167, 224], 7), ("command", [240, 112, 30], 4)):
        path = f"{mode}/xy/current_{field}"
        rr.log(path, rr.Points2D.from_fields(colors=color, radii=rr.Radius.ui_points(radius),
                                             draw_order=20 - radius), static=True)
        rr.send_columns(path, indexes=indexes,
                        columns=rr.Points2D.columns(positions=xy[field][window] * [1, -1]))


def summary(mode, cycle_ms, error):
    peak = np.max(np.abs(error))
    rms = np.sqrt(np.mean(np.square(error)))
    print(f"{mode}: peak absolute error {peak:g}, RMS {rms:g}")
    return f"## {mode}.csv\n\nCycle {cycle_ms:g} ms, {len(error)} samples. Peak absolute error {peak:g}, RMS {rms:g}.\n\n"


def with_summary(layout, notes, definition):
    rr.log("info", rr.TextDocument(
        f"# Tracking error\n\n{definition} in position units. Orange shows command and blue shows feedback.\n\n"
        + "".join(notes), media_type="text/markdown"), static=True)
    return bp.Tabs(layout, bp.TextDocumentView(origin="/info", name="Measurements"), active_tab=0)
