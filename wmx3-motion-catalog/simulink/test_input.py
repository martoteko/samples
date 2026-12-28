"""Exercise the real motion CLI with invalid data; no WMX3 SDK session required."""
import subprocess
import sys
import tempfile
from pathlib import Path

with tempfile.TemporaryDirectory() as tmp:
    directory = Path(tmp)
    rows = Path(sys.argv[2]).read_text().splitlines()
    assert len(rows) == 502
    for label, invalid in [
        ("gap", rows[:22] + rows[23:]),
        ("duplicate", rows[:22] + [rows[21]] + rows[22:]),
        ("missing end", rows[:-1]),
        ("nan", rows[:2] + ["1,nan"] + rows[3:]),
        ("jump", rows[:2] + ["1,5"] + rows[3:]),
        ("extra column", rows[:2] + ["1,0,0"] + rows[3:]),
        ("wrong origin", ["ms,position", "0,1"] + rows[2:]),
    ]:
        (directory / "points.csv").write_text("\n".join(invalid) + "\n")
        result = subprocess.run([sys.argv[1], str(directory / "no-sdk"), tmp, "simulink"],
                                capture_output=True, text=True, timeout=5)
        if result.returncode != 1 or not result.stderr.startswith(
                ("Expected 501 points", "Invalid point", "Out-of-range step")):
            raise RuntimeError(f"{label}: {result}")
        print("Rejected", label)
