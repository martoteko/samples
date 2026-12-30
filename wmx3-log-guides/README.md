# Logs, flight recorder, and simulated signals

These programs record the measurements behind five WMX3 feature guides:
[data log](https://teko.tokyo/en/wmx3/features/data-log/),
[memory log](https://teko.tokyo/en/wmx3/features/memory-log/),
[API log](https://teko.tokyo/en/wmx3/features/api-log/),
[flight recorder](https://teko.tokyo/en/wmx3/features/flight-recorder/), and
[simulated signals](https://teko.tokyo/en/wmx3/features/simulated-signals/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 on WSL2, 1 ms
communication cycle). The program runs only on Simulation. It stops when
another platform module is loaded or when communication is already active.
It moves axes 0 and 1 and writes input byte 0 and output bit 0.0, so use a
dedicated Simulation instance.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 data-log
```

The second argument is a new directory for the results. Run one mode at a
time, and let the previous Simulation instance exit before the next run.

| Mode | Time | What it records |
| --- | --- | --- |
| `data-log` | 5 s | One move on two channels (every cycle and every tenth cycle), the states after `StopLog`, a missing directory, and file rotation |
| `memory-log` | 15 s | Two modules on the same cycle, unread rows across a restart, reset, channel ownership, and the rows kept for expansion factors 1, 2, and 5 |
| `api-log` | 10 s | Calls from two devices, an excluded module, a recorded API buffer, the wait after `StopApiLog`, and lost records with a small buffer |
| `flight-recorder` | 30 s | An alarm on axis 1 while axis 0 moves, triggers with and without a reset, and a manual trigger 1000 cycles after the alarm |
| `flight-early-reset` | 6 s | The same alarms after calling `ResetFlightRecorder` before any trigger |
| `simulation` | 6 s | Home switch, amplifier alarm, servo-on feedback, limit switch, and inputs, with the axis state after every call |

The program prints a summary and writes CSV or text files under the output
directory. `api-log/<case>/records.csv` holds the decoded API log, and
`simulation/steps.csv` holds the state read about 60 ms after each call.

Cycle numbers and file sizes differ between runs. The communication cycle on
a virtual machine can skip or repeat a cycle number; the flight-recorder
summary counts these separately as `jitter`.
