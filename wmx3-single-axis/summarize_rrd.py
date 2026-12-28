"""Read cycle-indexed WMX3 recordings using rerun-sdk[catalog]==0.47.0."""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import rerun as rr


def metrics(frame):
    # Different modes can cover different cycles. Never carry values across gaps.
    names = frame.schema().names
    for name in sorted(names):
        if name.endswith(":Scalars:scalars"):
            data = frame.select(name).to_arrow_table().column(0).drop_null().to_pylist()
            values = np.asarray(data, dtype=float).ravel()
            signal = name.split(":")[0]
        elif name.endswith("/xy/current_command:Points2D:positions"):
            feedback = name.replace("/current_command:", "/current_feedback:")
            table = frame.select(name, feedback).to_arrow_table().drop_null()
            command, actual = (np.asarray(col.to_pylist(), dtype=float) for col in table.columns)
            values = np.linalg.norm(command - actual, axis=-1).ravel()
            signal = name.split("/xy/")[0] + "/xy/error"
        else:
            continue
        if values.size:
            yield signal, values.size, np.abs(values).max(), np.sqrt(np.mean(values ** 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", type=Path, nargs="+")
    args = parser.parse_args()
    writer = csv.writer(sys.stdout)
    writer.writerow(["recording", "signal", "samples", "peak_abs", "rms"])
    for path in args.recordings:
        with rr.server.Server(host="127.0.0.1", datasets={"data": [path.resolve()]}) as server:
            client = server.client()
            dataset = client.get_dataset("data")
            frame = dataset.reader(index="cycle_counter")
            for row in metrics(frame):
                writer.writerow([path.name, *row])


if __name__ == "__main__":
    main()
