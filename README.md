# WMX3 samples

日本語：制御技術のブログ [teko](https://teko.tokyo/) の記事で使っている、WMX3 のサンプルコードです。記事の一覧は [WMX3 サンプル](https://teko.tokyo/wmx3/samples/) にあります。シミュレーション専用なので、実機では動かさないでください。初めての方は、下の [Run your first sample](#run-your-first-sample) から `wmx3-single-axis` を動かしてみてください。

Runnable samples for [WMX3](https://teko.tokyo/en/wmx3/overview/), a PC-based motion controller. Most of them move simulated axes to answer a specific question, such as where an axis stops when its target changes mid-move, and record every engine cycle to a CSV file that you can plot.

The results are explained on the blog [teko](https://teko.tokyo/en/wmx3/samples/), with plots and the measured data to download. The articles are in English, Japanese, Korean, and Chinese.

> [!WARNING]
> **Use these samples in Simulation only, never with real hardware.** They switch servos on, move axes, and write outputs without the safety checks a machine needs. Most of them stop if any platform other than Simulation is loaded, but [`wmx3-rust-ffi`](wmx3-rust-ffi), [`wmx3-rerun`](wmx3-rerun), [`wmx3-rerun-memlog`](wmx3-rerun-memlog), and [`wmx3-user-memory`](wmx3-user-memory) do not check.

## Run your first sample

[`wmx3-single-axis`](wmx3-single-axis) moves one axis from 0 to 1000 in three ways: one way, out and back with the application waiting in between, and out and back with the return armed in the engine. The [article](https://teko.tokyo/en/wmx3/samples/single-axis/) compares the results.

Stop any other WMX3 communication session first. WMX3 runs without a license, but stops communication after 6 hours.

### Windows

You need:

- WMX3 3.7.0.0 Windows Edition, with Simulation selected
- Visual Studio with the **Desktop development with C++** workload and the Windows SDK
- Python, for the plots

Run these commands in an **x64** Visual Studio Developer PowerShell. Change `$sdk` if WMX3 is installed elsewhere.

```powershell
git clone https://github.com/martoteko/samples.git
cd samples\wmx3-single-axis
$sdk = 'C:\Program Files\SoftServo\WMX3'
.\build.ps1 -Wmx3Sdk $sdk
.\build\motion.exe $sdk position position.csv
.\build\motion.exe $sdk wait wait.csv
.\build\motion.exe $sdk trigger trigger.csv
python -m pip install rerun-sdk==0.47.0
python to_rrd.py . comparison-states.rrd
python -m rerun comparison-states.rrd
```

### Linux

You need x86_64 Linux with `git`, `curl`, `g++`, and Python 3 with `venv`. These steps were tried on Ubuntu 24.04. `setup-linux.sh` downloads and installs WMX3 3.7, and sets up Python for the plots in `/opt/rerun-venv`.

```bash
git clone https://github.com/martoteko/samples.git
cd samples/wmx3-single-axis
sudo ./setup-linux.sh
./build.sh
./build/motion /opt/wmx3 position position.csv
./build/motion /opt/wmx3 wait wait.csv
./build/motion /opt/wmx3 trigger trigger.csv
/opt/rerun-venv/bin/python to_rrd.py . comparison-states.rrd
/opt/rerun-venv/bin/python -m rerun comparison-states.rrd
```

If you have no root access, follow [Without root](wmx3-single-axis/README.md#without-root).

### What you get

Each run prints `Captured … cycles` and writes one CSV file with the position, velocity, and state of the axis in every cycle. The last command opens the three runs in the [Rerun](https://rerun.com/) viewer.

A run never overwrites a CSV file, so use a new name to repeat it. If `CreateDevice` fails with error 1281, delete the leftover `.partial` file and run the command again.

## Folders and articles

Each folder has its own README with the commands and requirements, except `wmx3-rust-ffi`, `wmx3-rerun`, and `wmx3-rerun-memlog`, which are explained in their articles. The READMEs under `wmx3-c-api` are in Japanese.

### Motion

| Folder | What it shows | Runs on | Articles |
| --- | --- | --- | --- |
| [`wmx3-single-axis`](wmx3-single-axis) | Positioning, waiting, target changes, stops, and two-axis paths. Start here. | Windows, Linux | [Single-axis round trips](https://teko.tokyo/en/wmx3/samples/single-axis/), [positioning completion](https://teko.tokyo/en/wmx3/samples/settling/), [corner blending](https://teko.tokyo/en/wmx3/samples/corner-blending/), and [more](https://teko.tokyo/en/wmx3/samples/) |
| [`wmx3-motion-catalog`](wmx3-motion-catalog) | Over 100 small comparisons: profiles, interpolation, synchronization, E-CAM, homing, compensation, events, and buffers | Windows, Linux | Most articles in the [sample list](https://teko.tokyo/en/wmx3/samples/) |
| [`wmx3-motion-scenarios`](wmx3-motion-scenarios) | Eight comparisons of overrides, synchronization, and limits | Windows | [Gap between moves](https://teko.tokyo/en/wmx3/samples/motion-gap/), [override while accelerating](https://teko.tokyo/en/wmx3/samples/override-acceleration/), [same-time override](https://teko.tokyo/en/wmx3/samples/same-time-override/), [soft limit](https://teko.tokyo/en/wmx3/samples/soft-limit/), [superimposed move and Stop](https://teko.tokyo/en/wmx3/samples/superimpose-stop/), sync: [start](https://teko.tokyo/en/wmx3/samples/sync-start-moving/), [slave command](https://teko.tokyo/en/wmx3/samples/sync-slave-command/), [release](https://teko.tokyo/en/wmx3/samples/sync-release/) |
| [`wmx3-wait-observations`](wmx3-wait-observations) | What `Wait` does on a timeout, and when each wait condition is met | Windows | [Wait timeout](https://teko.tokyo/en/wmx3/samples/wait-budget/), [wait conditions](https://teko.tokyo/en/wmx3/samples/wait-start-conditions/) |
| [`wmx3-app-crash`](wmx3-app-crash) | What an axis does when its application crashes or freezes | Linux | [Crash during a move](https://teko.tokyo/en/wmx3/samples/app-crash/), [stopping the axis](https://teko.tokyo/en/wmx3/samples/app-crash-stop/) |
| [`wmx3-pick-and-place`](wmx3-pick-and-place) | One small device built in four parts: homing, one cycle, overlapping moves, and recovery | Linux | [Homing](https://teko.tokyo/en/wmx3/pick-and-place/homing/), [one cycle](https://teko.tokyo/en/wmx3/pick-and-place/cycle/), [overlapping moves](https://teko.tokyo/en/wmx3/pick-and-place/overlap/), [recovery](https://teko.tokyo/en/wmx3/pick-and-place/recovery/) |

### I/O, memory, and logs

| Folder | What it shows | Runs on | Articles |
| --- | --- | --- | --- |
| [`wmx3-sim-input`](wmx3-sim-input) | Whether two simulated inputs change in the same cycle | Windows | [Simulated inputs](https://teko.tokyo/en/wmx3/samples/sim-input-batch/) |
| [`wmx3-user-memory`](wmx3-user-memory) | Passing values between two applications | Linux | [User memory](https://teko.tokyo/en/wmx3/samples/user-memory-exchange/) |
| [`wmx3-api-log`](wmx3-api-log) | Finding the call that made a move fail | Linux | [API log](https://teko.tokyo/en/wmx3/getting-started/api-log-trace/) |
| [`wmx3-data-log-trigger`](wmx3-data-log-trigger) | Recording the cycles around an event | Linux | [Data log trigger](https://teko.tokyo/en/wmx3/getting-started/data-log-trigger/) |
| [`wmx3-memory-log-overflow`](wmx3-memory-log-overflow) | Which cycles are lost when the memory log fills up | Linux | [Memory log overflow](https://teko.tokyo/en/wmx3/getting-started/memory-log-overflow/) |

### ROS 2, robots, and other languages

| Folder | What it shows | Runs on | Articles |
| --- | --- | --- | --- |
| [`wmx3-r2`](wmx3-r2) | Moving axes and a six-axis arm from ROS 2 with [WMX R2](https://github.com/movensys/wmx-r2) | Linux | [What is ROS 2?](https://teko.tokyo/en/wmx3/samples/r2-about-ros2/), [first move of the arm](https://teko.tokyo/en/wmx3/samples/r2-arm-first-move/), and [more](https://teko.tokyo/en/wmx3/samples/) |
| [`wmx3-robot-option`](wmx3-robot-option) | Moving a six-axis arm from C++ with the Robot Option | Linux | [Straight line of a six-axis arm](https://teko.tokyo/en/wmx3/samples/robot-line/), [feature guide](https://teko.tokyo/en/wmx3/features/robot-option/) |
| [`wmx3-c-api`](wmx3-c-api) | A C library for WMX3, with [bindings](wmx3-c-api/bindings) for Python, C#, Go, Rust, and about 20 other languages | Linux (Windows build steps included) | [Comparison of the languages](https://teko.tokyo/en/wmx3/samples/bindings/), [timeout in C](https://teko.tokyo/en/wmx3/samples/wait-timeout-c/), [LabVIEW](https://teko.tokyo/en/wmx3/samples/labview-panel/) |
| [`wmx3-rust-ffi`](wmx3-rust-ffi) | Calling the WMX3 C++ API from Rust | Windows | [WMX3 from Rust](https://teko.tokyo/en/wmx3/tips/wmx-rust/) |
| [`wmx3-rerun`](wmx3-rerun) | Plotting positions from Rust in Rerun | Windows | [Logs in Rerun](https://teko.tokyo/en/wmx3/tips/wmx-rerun/) |
| [`wmx3-rerun-memlog`](wmx3-rerun-memlog) | The same plot without missing cycles, using the memory log | Windows | [Logs without gaps](https://teko.tokyo/en/wmx3/tips/wmx-rerun-memlog/) |

### Feature guides

These programs record the measurements for feature guides that are not published yet. They run on Linux.

| Folder | What it covers |
| --- | --- |
| [`wmx3-profile-guides`](wmx3-profile-guides) | Motion profiles, changes during a move, velocity and torque control |
| [`wmx3-sequence-guides`](wmx3-sequence-guides) | Planned velocity override, API buffers, dynamic targets, and two-axis moves |
| [`wmx3-event-guides`](wmx3-event-guides) | Triggers, events, touch probe, and position synchronous output |
| [`wmx3-io-guides`](wmx3-io-guides) | Digital and analog I/O, initial outputs, and user memory |
| [`wmx3-log-guides`](wmx3-log-guides) | Data, memory, and API logs, flight recorder, and simulated signals |

## About this repository

This is a personal project, not an official Movensys product or sample collection. For questions, leave a comment on the related article. Comments are public.

The code is released under the [MIT License](LICENSE). WMX3 is not included and has its own license.
