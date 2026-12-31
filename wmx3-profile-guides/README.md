# Jerk-limited, jerk ratio, and Advanced-S profiles

This program records the measurements behind the
[jerk-limited and Advanced-S guide](https://teko.tokyo/en/wmx3/features/jerk-profiles/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 virtual machine, 1 ms
communication cycle). Use a dedicated Simulation instance: the program turns
on and moves axis 0.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 jerk
```

The second argument is a new directory for the CSV files. A run takes about
100 seconds. Let the previous engine exit before the next run.

| Mode | What it records |
| --- | --- |
| `jerk` | Moving time and peak values for the ratio, limit, and fixed velocity profiles, short moves, rejected values, and `Stop` while speeding up |

`jerk-summary.csv` has one row for each case. `jerk-trace.csv` holds the first
320 cycles of the cases shown in the guide. `total_ms` counts the recorded
cycles, including the first one at velocity 0. Acceleration and jerk are
differences of the command velocity between cycles, so a profile that changes
acceleration at once shows a jerk that depends on the cycle time.

The stop cases depend on when the application calls `Stop`, so they shift by a
few cycles between runs. The program does not measure vibration.
