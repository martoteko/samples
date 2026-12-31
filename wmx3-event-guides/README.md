# Triggers, events, touch probes, and position synchronous output

This program records the measurements behind four WMX3 feature guides:
[triggers](https://teko.tokyo/en/wmx3/features/trigger/),
[events](https://teko.tokyo/en/wmx3/features/event/),
[touch probe](https://teko.tokyo/en/wmx3/features/touch-probe/), and
[position synchronous output](https://teko.tokyo/en/wmx3/features/position-synchronous-output/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 virtual machine, 1 ms
communication cycle). Use a dedicated Simulation instance: the program moves
axes 0 to 3, writes input and output byte 0, removes every registered event,
and stops and restarts communication.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 trigger
```

The second argument is a new directory for the CSV files. Run one mode at a
time, and let the previous engine exit before the next run.

| Mode | What it records |
| --- | --- |
| `trigger` | Start time and speed for each condition, distances on an arc, what cancels a waiting move, and an input combined with a distance |
| `event` | Output for each option, enabling while the condition holds, `AndEvent` and ID order, replacing and removing, and events after `CloseDevice` and a communication restart |
| `probe` | Latched position by speed and direction, what clears a latch, and the hardware touch probe status with values supplied by Simulation |
| `pso` | Output for each comparison on a round trip, points and intervals, starting and stopping, the output mask, and a channel that was never set |

Input times depend on the application thread, so they shift by a few cycles
between runs. The hardware touch probe results show only how the status
changes. They do not describe the accuracy of a drive.
