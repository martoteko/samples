# Observe memory-log overflow

This sample uses WMX3 3.7.0.0 on Linux x86_64. It checks for Simulation and
refuses to run when communication is already active. It collects command
position and the engine cycle counter for stationary axis 0 without issuing
servo or motion commands.

Each case opens its own channel (0, 1, or 2) with the same settings and
drains the initial samples to establish a reference cycle. It
then compares a 300-cycle pause, a 1600-cycle pause, and a 1600-cycle window
with reads scheduled every 200 cycles. The sample stops the memory log and
drains the remaining batches at the end of each case. The batch rows show
count, first and last engine cycle, missing cycles since the preceding
batch, and the overflow flag returned by that read. The total rows exclude
the initial samples and report the measured span and missing count.

Use a dedicated Simulation instance. Prepare the SDK as described in the
[single-axis setup instructions](../wmx3-single-axis/README.md#without-root).
Set `sdk` to the SDK directory containing `wmx3_engine`, then run from
`wmx3-memory-log-overflow`:

```bash
g++ -std=c++17 -I"$sdk/include" observe.cpp -L"$sdk/lib" \
  -lcoremotionapi -llogapi -lwmx3api -limdll -pthread -ldl -o observe
../wmx3-single-axis/run-unprivileged.sh ./observe "$sdk"
```

When repeating a test, let the previous Simulation instance exit before
starting the next one. For the known `CreateDevice` error 1281 between
successive rootless runs, see the setup instructions above.
