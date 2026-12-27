# WMX3 axis motion after the application dies

This C++ sample records what axis 0 does when the application that started its move ends at position 500 of a move to 2000. A recorder process keeps the engine's memory log. A child process starts the move and then ends in one of several ways. Another set of runs checks the engine when no other program is connected.

It is for x86_64 Linux and Simulation only: the ways to end use POSIX signals. The sample checks the loaded platform and exits if it is anything but Simulation. Stop any existing WMX3 communication session before running it.

```bash
sudo ../wmx3-single-axis/setup-linux.sh
./build.sh
./build/app_crash /opt/wmx3 logs no-event-kill:1 close-event-kill:1 timeout-event-kill:1 timeout-event-hang:1
/opt/rerun-venv/bin/python to_rrd.py app-crash logs 1 app-crash.rrd
```

`:1` is the run number added to the file name. The program never overwrites a CSV.

| Mode | Engine event that stops the axis | How the application ends | Watchdog |
| --- | --- | --- | --- |
| `no-event-kill` | none | `SIGKILL` | 1000 ms |
| `close-event-close` | `DeviceCloseEvent` | `CloseDevice` | 1000 ms |
| `close-event-kill` | `DeviceCloseEvent` | `SIGKILL` | 1000 ms |
| `timeout-event-kill` | `DeviceTimeoutEvent` | `SIGKILL` | 1000 ms |
| `timeout-event-kill-2000` | `DeviceTimeoutEvent` | `SIGKILL` | 2000 ms |
| `timeout-event-freeze` | `DeviceTimeoutEvent` | `SIGSTOP` (every thread stops) | 1000 ms |
| `timeout-event-hang` | `DeviceTimeoutEvent` | the main thread waits forever | 1000 ms |

The next modes stop the axis from code instead of an engine event. Each uses a limit of 100 ms of silence.

| Mode | Code that stops the axis | How the application ends |
| --- | --- | --- |
| `uncaught-throw` | none | an uncaught C++ exception |
| `catch-throw` | a `catch` around the main loop | a C++ exception |
| `thread-hang` | a thread of the application watches the main loop | the main thread waits forever |
| `process-kill` | another process reads a heartbeat from a pipe | `SIGKILL` |
| `process-hang` | the same process | the main thread waits forever |
| `process-resume` | the same process | the main thread waits 300 ms, then tries to move again |
| `monitor-lost` | the application, when its heartbeat cannot be sent | it does not: the monitoring process gets `SIGKILL` |

The application and the monitoring process watch each other. The monitoring process waits for the first heartbeat before it answers that it is ready, and the application moves the axis only after that answer. Once the monitoring process has stopped the axis it ends, so an application that resumes fails to send its next heartbeat and does not command another move. The watching thread and the monitoring process each have their own connection.

```bash
./build/app_crash /opt/wmx3 logs catch-throw:1 process-kill:1 process-hang:1 monitor-lost:1
/opt/rerun-venv/bin/python to_rrd.py app-crash-stop logs 1 app-crash-stop.rrd
```

The `event` column marks the cycle that the application read just before it ended. `silent_ms` is the watchdog count of the application's device, sampled every few milliseconds: the time since the engine last heard from it.

## Without another connected program

```bash
./build/app_crash /opt/wmx3 alone 1000:event-spare
```

The first connection gets device ID 0, and `SetEvent` rejects both device events for it with error 1560 (`1000:event` shows this). `1000:event-spare` opens a spare connection first, so that the application gets ID 1. `0` keeps the default watchdog, `1000` sets it, and `1000:quit` also calls `AutoQuitWithoutActiveDev(true)`. The program waits up to 20 seconds for the engine to quit, then reports the axis position.

It was tried with WMX3 3.7.0.0 on Ubuntu 24.04 with a kernel without PREEMPT_RT.
