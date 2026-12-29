"""Check the four replays against the adjacent CSV files with rerun-sdk[catalog]."""
from pathlib import Path
import sys

import numpy as np
import rerun as rr
from to_scan_rrd import CONDITIONS, SPEEDS, load


def check(reader, name, cycles, ms, expected):
    table = reader.select("cycle_counter", "elapsed", name).to_arrow_table().drop_null().sort_by("cycle_counter")
    np.testing.assert_array_equal(table.column(0).to_numpy(), cycles)
    elapsed = table.column(1).to_numpy().astype("timedelta64[ns]").astype(float) / 1e6
    np.testing.assert_allclose(elapsed, ms, atol=1e-5)
    values = np.array(table.column(2).to_pylist(), dtype=float).reshape(expected.shape)
    np.testing.assert_allclose(values, expected, atol=1e-4, rtol=0)
    print(name, len(values), "OK")


path = Path(sys.argv[1] if len(sys.argv) > 1 else "inspection.rrd").resolve()
with rr.server.Server(host="127.0.0.1", datasets={"data": [path]}) as server:
    client = server.client()
    dataset = client.get_dataset("data")
    reader = dataset.reader(index="cycle_counter")
    for speed in SPEEDS:
        for kind in CONDITIONS:
            mode = f"scan-{kind}-{speed}"
            cycles, cmd, fb, bit, edges = load(path.parent / (mode + ".csv"))
            ms = cycles - cycles[0]
            check(reader, f"/{mode}/out:Scalars:scalars", cycles, ms, bit)
            for axis, node in enumerate(("x", "x/y")):
                expected = np.zeros((len(ms), 3))
                expected[:, axis] = fb[:, axis]
                check(reader, f"/{mode}/stage/{node}:Transform3D:translation", cycles, ms, expected)
            for i, at in enumerate(edges):
                check(reader, f"/{mode}/stage/edge_{i+1}:Points3D:positions",
                      cycles[[at]], ms[[at]], np.array([[*cmd[at], 355]]))
