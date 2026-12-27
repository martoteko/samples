# Trace a rejected StartPos with the API log

This C++ example uses Linux x86_64 WMX3 3.7.0.0 in Simulation. It records
`SetServoOn(0, false)` followed by `StartPos` on axis 0 twice, first with
the default command-only behavior, then with CoreMotion responses enabled.
The decoded output identifies the device, log ID, command or response, and
the decoded message for each CoreMotion record.

Use a dedicated Simulation instance. The program checks the platform and
refuses to start communication if there is already a session. See the
[single-axis setup instructions](../wmx3-single-axis/README.md#without-root)
for preparing the Simulation SDK and rootless runner. Set `sdk` to the SDK
directory that contains `wmx3_engine`, then run from `wmx3-api-log`:

```bash
g++ -std=c++17 -Wno-deprecated-declarations -I"$sdk/include" trace.cpp \
  -L"$sdk/lib" -lcoremotionapi -llogapi -lwmx3api -limdll -pthread -ldl -o trace
../wmx3-single-axis/run-unprivileged.sh ./trace "$sdk" capture
```

Give each run a new output directory. The timestamped `.dat` files in
`commands-only/` and `with-response/` remain available for inspection.
