"""Convert two or more WMX3 observation CSVs to one Rerun recording."""
import csv
import sys
from pathlib import Path

import rerun as rr
import rerun.blueprint as bp


def record(output, sources):
    with rr.RecordingStream(output.stem) as recording:
        recording.save(output)
        columns = []
        notes = []
        for source in sources:
            root = source.stem
            with source.open(newline="", encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
            notes.append(f"- {root}.csv, {rows[0]['cycle_ms']} ms per cycle, "
                         f"cycles {rows[0]['cycle']}–{rows[-1]['cycle']}, {len(rows)} rows")
            zero = next(int(row["cycle"]) for row in rows if any(marker in row["event"] for marker in ("before SetInBit(0,0,1)", "before SetInBits")))
            fields = ("input_bit_0", "input_bit_1")
            for row in rows:
                cycle = int(row["cycle"])
                recording.set_time("cycle_counter", sequence=cycle)
                recording.set_time("since_injection", duration=(cycle-zero)*float(row["cycle_ms"])/1000)
                for bit, field in enumerate(fields):
                    recording.log(f"{root}/{field}", rr.Scalars((int(row["input"]) >> bit) & 1))
                if row["event"]:
                    recording.log(f"{root}/events", rr.TextLog(row["event"]))
            columns.append(bp.Vertical(
                *(bp.TimeSeriesView(origin=f"{root}/{field}", name=f"{root} · {field}") for field in fields),
                bp.TextLogView(origin=f"{root}/events", name="API calls"),
            ))
        tables = [
            bp.DataframeView(origin=f"/{root}", name=root,
                             query=bp.archetypes.DataframeQuery(
                                 timeline="cycle_counter", auto_scroll=True,
                                 # Leave out the colors and names of the plots.
                                 select=["cycle_counter", *[f"/{root}/{field}:Scalars:scalars" for field in fields],
                                         f"/{root}/events:TextLog:text"]))
            for root in (source.stem for source in sources)
        ]
        recording.log("info", rr.TextDocument("# Measurements\n\n" + "\n".join(notes),
                                            media_type="text/markdown"), static=True)
        tables.append(bp.TextDocumentView(origin="/info", name="Measurements"))
        layout = bp.Tabs(bp.Horizontal(*columns, name="Signals"), *tables, active_tab=0)
        recording.send_blueprint(bp.Blueprint(
            layout,
            bp.TimePanel(state="collapsed", timeline="since_injection"),
            collapse_panels=True,
        ))


if __name__ == "__main__":
    record(Path(sys.argv[1]), [Path(source) for source in sys.argv[2:]])


