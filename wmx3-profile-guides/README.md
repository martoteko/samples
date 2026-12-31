# Motion profile guides

This program records the measurements behind two WMX3 feature guides:
[jerk-limited and Advanced-S](https://teko.tokyo/en/wmx3/features/jerk-profiles/) and
[two-velocity, constant deceleration, and moving average](https://teko.tokyo/en/wmx3/features/two-velocity-and-moving-average/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 virtual machine, 1 ms
communication cycle). Use a dedicated Simulation instance: the program turns
on and moves axis 0. The `segments` mode also changes the moving average setting
of axis 0 and restores it at the end.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 jerk
```

The second argument is a new directory for the CSV files. `jerk` takes about
100 seconds and `segments` about 60. Let the previous engine exit before the next run.

| Mode | What it records |
| --- | --- |
| `jerk` | Moving time and peak values for the ratio, limit, and fixed velocity profiles, short moves, rejected values, and `Stop` while speeding up |
| `segments` | Two-velocity moves by distance, constant deceleration toward a new target, moving average times, and the moving average setting of the axis |

Each `*-summary.csv` has one row for each case, and each `*-trace.csv` holds the
recordings shown in the guide. Speed-up recordings are cut at 320 cycles. `total_ms` counts the recorded
cycles, including the first one at velocity 0. Acceleration and jerk are
differences of the command velocity between cycles, so a profile that changes
acceleration at once shows a jerk that depends on the cycle time.

Cases with a command during a move depend on when the application calls it, so
they shift by a few cycles between runs. The program does not measure vibration.
