"""Join the capture sample's trigger file and reference by engine cycle."""
import argparse
import csv
from decimal import Decimal
from pathlib import Path

THRESHOLD = Decimal("10")
PRE_CYCLES = 80
POST_CYCLES = 80


def as_cycle_map(samples):
    positions = {}
    for cycle, position in samples:
        if positions and cycle != previous + 1:
            raise ValueError(f"Nonconsecutive cycle: {previous} then {cycle}")
        positions[cycle] = position
        previous = cycle
    if not positions:
        raise ValueError("No samples")
    return positions


def read_captures(folder):
    with (folder / "reference.csv").open(newline="") as stream:
        memory = as_cycle_map(
            (int(row["cycle"]), Decimal(row["command_position"]))
            for row in csv.DictReader(stream)
        )
    with (folder / "triggered.txt").open() as stream:
        if stream.readline().split() != ["CYCLE", "CMDPOS0"]:
            raise ValueError("Unexpected data-log columns")
        file = as_cycle_map(
            (int(cycle), Decimal(position))
            for cycle, position in (line.split() for line in stream)
        )
    if len(file) != POST_CYCLES:
        raise ValueError(f"Expected {POST_CYCLES} file samples, got {len(file)}")
    if any(memory.get(cycle) != position for cycle, position in file.items()):
        raise ValueError("Data log and memory log disagree on their common cycles")
    return memory, file


def join_window(folder):
    memory, file = read_captures(folder)
    crossing = next((cycle for cycle, pos in memory.items() if pos > THRESHOLD), None)
    if crossing is None:
        raise ValueError("Threshold crossing absent in the memory log")
    first_file = next(iter(file))
    if first_file < crossing or first_file > crossing + POST_CYCLES:
        raise ValueError("First file sample is outside the trigger window")
    window = range(crossing - PRE_CYCLES, crossing + POST_CYCLES + 1)
    if any(cycle not in memory and cycle not in file for cycle in window):
        raise ValueError("Missing cycle in the requested window")
    with (folder / "window.csv").open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("cycle", "relative_cycle", "command_position", "source"))
        for cycle in window:
            if cycle in file:
                writer.writerow((cycle, cycle - crossing, file[cycle], "data-log"))
            else:
                writer.writerow((cycle, cycle - crossing, memory[cycle], "memory-log"))
    print(f"Crossing: {crossing}; first data-log sample: {first_file} (+{first_file - crossing} cycles)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="new output folder from capture")
    join_window(parser.parse_args().folder)
