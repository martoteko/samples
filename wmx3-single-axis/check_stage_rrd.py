"""Read the RRD back with rerun-sdk[catalog] and compare all cycles to CSV."""
import sys
from pathlib import Path
import numpy as np
import rerun as rr
from to_stage_rrd import load, MODES

path = Path(sys.argv[1] if len(sys.argv) > 1 else "xy-stage.rrd").resolve()
with rr.server.Server(host="127.0.0.1", datasets={"data":[path]}) as s:
    client = s.client()
    dataset = client.get_dataset("data")
    f = dataset.reader(index="cycle_counter")
    for mode in MODES:
        ms, cycles, xy = load(path.parent, mode)
        for suffix, values in [
            ("stage/x:Transform3D:translation", np.c_[xy["feedback"][:, 0], 0*ms, 0*ms]),
            ("stage/x/y:Transform3D:translation", np.c_[0*ms, xy["feedback"][:, 1], 0*ms]),
            ("xy/current_command:Points2D:positions", xy["command"] * [1, -1]),
            ("xy/current_feedback:Points2D:positions", xy["feedback"] * [1, -1]),
            ("error/normal:Scalars:scalars", (2*xy["command"][:,1]-xy["command"][:,0])/np.sqrt(5)),
        ]:
            name = f"/{mode}/{suffix}"
            tab = f.select("cycle_counter", "since_axis0_start", name).to_arrow_table().drop_null().sort_by("cycle_counter")
            np.testing.assert_array_equal(tab.column(0).to_numpy(), cycles)
            np.testing.assert_allclose(tab.column(1).to_numpy().astype("timedelta64[ns]").astype(float)/1e6, ms, atol=1e-5)
            got = np.array(tab.column(2).to_pylist(), dtype=float).reshape(values.shape)
            np.testing.assert_allclose(got, values, atol=1e-4, rtol=0)
            print(name, len(got), "ok")
