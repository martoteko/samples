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
        for source in sources:
            root = source.stem
            with source.open(newline="", encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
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
        recording.send_blueprint(bp.Blueprint(
            bp.Horizontal(*columns),
            bp.TimePanel(state="collapsed", timeline="since_injection"),
            collapse_panels=True,
        ))


if __name__ == "__main__":
    record(Path(sys.argv[1]), [Path(source) for source in sys.argv[2:]])


