# Record a window around a WMX3 data-log trigger

The Linux x86_64 example uses WMX3 3.7.0.0 in Simulation with a 1 ms cycle.
It starts a reference memory log, then arms an 80 ms data log on a
CoreMotion event. Axis 0 moves from 0 to 30 and the event condition is that
command position exceeds 10. The event has no motion or I/O action.
The sample accepts only a fresh Simulation at position 0, refuses an existing
communication session and switches the simulated servo off when it exits.

The folder contains `triggered.txt` (raw data log) and `reference.csv`
(memory log). The Python script checks that both logs agree on their common
cycles. It writes `window.csv` with 80 cycles before the crossing, the
crossing cycle, and 80 cycles after it, preserving the source of each row.

Prepare the SDK as described in the
[single-axis setup instructions](../wmx3-single-axis/README.md#without-root).
Set `sdk` to the SDK directory containing `wmx3_engine` and run from
`wmx3-data-log-trigger` with a new output directory:

```bash
g++ -std=c++17 -I"$sdk/include" capture.cpp -L"$sdk/lib" \
  -lcoremotionapi -llogapi -leventapi -lwmx3api -limdll -pthread -ldl -o capture
../wmx3-single-axis/run-unprivileged.sh ./capture "$sdk" result
python3 join_window.py result
```
