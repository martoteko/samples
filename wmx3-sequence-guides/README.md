# Planned velocity override, API buffers, dynamic target positions, and two-axis moves

This program records the measurements behind five WMX3 feature guides:
[planned velocity override](https://teko.tokyo/en/wmx3/features/planned-velocity-override/),
[API buffers](https://teko.tokyo/en/wmx3/features/api-buffer/),
[API buffer branches and fault watch](https://teko.tokyo/en/wmx3/features/api-buffer-flow/),
[dynamic target positions](https://teko.tokyo/en/wmx3/features/dynamic-target/), and
[linear and coordinated moves](https://teko.tokyo/en/wmx3/features/linear-coordinated/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 virtual machine, 1 ms
communication cycle). Use a dedicated Simulation instance: the program moves
axes 0 to 3, raises simulated faults on axis 1, writes input and output byte 0
and user memory byte 0, removes every registered event, and stops and restarts
communication.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 planned
```

The second argument is a new directory for the CSV files. Run one mode at a
time, and let the previous engine exit before the next run.

| Mode | What it records |
| --- | --- |
| `planned` | Speed for each comparison on a round trip, where to place a point, moves that are and are not affected, stopping, and speeds of 0 and below |
| `buffer` | Gaps between commands, states and block counts, waiting, `Halt`, `Rewind`, `Clear` and `Free`, options, errors, and memory use |
| `flow` | Branches by input, waiting for a result with a timeout, the truth table of each gate, and invalid trees |
| `watch` | Axis 0 after a fault on axis 1 with and without a watch, the error codes, and a second fault after recovery |
| `dynamic` | When a changed target is used, shared channels, linear interpolation, and handing over targets in a repeated sequence |
| `linear` | Path, speed, and arrival of three ways to move two axes, axis limits, follower speed shapes, actions partway, and rejected commands |

`Sleep`, and gaps that depend on the application thread, shift by a few cycles
between runs. The faults come from Simulation functions. They do not describe
the stopping distance of a machine.
