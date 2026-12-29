# WMX3 single-axis motion in simulation

This C++ sample compares absolute positioning, issuing a return after `Wait`, and arming the return on the engine's `AxisIdle` trigger. It checks the loaded platform before starting communication and requires Simulation as the only platform.

On Windows, use WMX3 3.7.0.0 Windows Edition with Simulation selected, and an x64 Visual Studio Developer PowerShell with the **Desktop development with C++** workload and Windows SDK installed. Stop any existing WMX3 communication session before running the sample.

```powershell
.\build.ps1
$sdk = 'C:\Program Files\SoftServo\WMX3'
.\build\motion.exe $sdk position position.csv
.\build\motion.exe $sdk wait wait.csv
.\build\motion.exe $sdk trigger trigger.csv
```

Pass `-Wmx3Sdk` to the build script if the SDK is elsewhere, and pass the same SDK path when running the executable. Keep the copied `IMDll.dll` beside the executable. Use new file names when repeating a run. An aborted capture can leave a `.partial` file for inspection.

The engine memory log supplies the cycle number, command and feedback positions, command velocity, and both operation state codes. Each trace starts relative to its own initial command position. The code checks for buffer overflow, missed cycles and the expected endpoint.

## Linux

The same source also builds on x86_64 Linux. It was tried on Ubuntu 24.04 with a kernel without PREEMPT_RT, in Simulation only. `setup-linux.sh` downloads WMX3 3.7 from the MOVENSYS GitHub release, checks its SHA-256, installs both packages, and creates a Python environment for Rerun in `/opt/rerun-venv`. Run it as root.

```bash
sudo ./setup-linux.sh
./build.sh
./build/motion /opt/wmx3 position position.csv
./build/motion /opt/wmx3 wait wait.csv
./build/motion /opt/wmx3 trigger trigger.csv
/opt/rerun-venv/bin/python to_rrd.py . comparison-states.rrd
```

Use the mode names and arguments of the PowerShell examples below in the same way. When runs follow each other closely, `CreateDevice` occasionally fails with error 1281; delete the leftover `.partial` file and run the mode again. Without a license, WMX3 stops communication after 6 hours. Do not use the wall-clock timing of a shared or virtual machine to judge jitter.

To overlay Windows and Linux runs, put the Windows `position.csv`, `wait.csv` and `trigger.csv` in one directory. Name the Linux files `position-1.csv`, `wait-1.csv` and `trigger-1.csv`, then run:

```bash
/opt/rerun-venv/bin/python to_platform_rrd.py <Windows directory> <Linux directory> comparison.rrd
```

### Without root

Some cloud environments give no root access. WMX3 then fails with error 259, because it cannot write to `/usr/local/share/.shm`, or with error 1281, because it cannot raise thread priorities. These commands need neither root nor `sudo`:

```bash
dir=$HOME/wmx3    # any directory you can write to
./setup-linux.sh --unprivileged "$dir"
sdk=$dir/opt/wmx3
./build.sh "$sdk"
./run-unprivileged.sh ./build/motion "$sdk" position position.csv
./run-unprivileged.sh ./build/motion "$sdk" wait wait.csv
./run-unprivileged.sh ./build/motion "$sdk" trigger trigger.csv
"$dir"/opt/rerun-venv/bin/python to_rrd.py . comparison-states.rrd
```

`run-unprivileged.sh` also runs the other samples. Error 1281 can still occur when runs follow each other closely; run that mode again. It loads a small library, `unprivileged.c`, that keeps those files in `/tmp/wmx3-<user ID>` and leaves the engine threads at normal priority. WMX3 itself is not modified, but this is not a setup supported by the vendor. Use it only to record simulations, never with real hardware or to judge real-time behavior. Do not run it at the same time as WMX3 started by another user. If root ran WMX3 earlier on the same machine, a leftover `/dev/shm/sem.CoordinateExecDataMutex.mtx` makes it fail with error 263 until root deletes that file.

## Rerun recording

To make an interactive recording from the three CSV files, use Python:

```powershell
python -m pip install rerun-sdk==0.47.0
python to_rrd.py . comparison-states.rrd
```

## Position completion flags

With the same SDK and Simulation setup, run:

```powershell
.\build\motion.exe $sdk status position-status.csv
python to_status_rrd.py position-status.csv position-status.rrd
```

The status mode moves axis 0 once. It sets tolerances of 20 for InPos and 1
for PosSet and DelayedPosSet, with a DelayedPosSet delay of 20 ms.
It restores the original feedback parameters at exit. The CSV includes
InPos, CmdDistributionEnd, PosSet, and DelayedPosSet from the same memory-log
frame as the positions and operation state.

## Speed and acceleration comparison

The optional position-mode arguments are the velocity and the acceleration.
The sample uses the same value for deceleration. Position units are user units.

```powershell
.\build\motion.exe $sdk position baseline.csv 4000 40000
.\build\motion.exe $sdk position speed.csv 8000 40000
.\build\motion.exe $sdk position acceleration.csv 4000 80000
python to_profile_rrd.py . comparison-profile.rrd
```

## Two-axis start and arrival

Use WMX3 Simulation with axes 0 and 1 and the AdvancedMotion module enabled.
Both modes move axis 0 by 1000 and axis 1 by 500. Batch StartPos starts two
independent moves. StartCoordinatedPos fits the second axis to the first
axis's duration. Both axes are recorded in the same memory-log frame.

```powershell
.\build\motion.exe $sdk paired paired.csv
.\build\motion.exe $sdk coordinated coordinated.csv
python to_two_axis_rrd.py . two-axis.rrd
```

## Coordinated positioning and linear interpolation

Use the same two-axis Simulation setup. Both modes move axis 0 by 1000
and axis 1 by 500. The coordinated profile sets the first axis speed,
while the interpolation profile sets the path speed.

```powershell
.\build\motion.exe $sdk coordinated coordinated.csv
.\build\motion.exe $sdk linear linear.csv
python to_linear_rrd.py . comparison.rrd
```

### Replay the two moves on a 3D XY stage

Run these commands in this folder with the two CSVs above. To skip motion
generation, download [coordinated.csv](https://teko.tokyo/samples/wmx3-linear/coordinated.csv)
and [linear.csv](https://teko.tokyo/samples/wmx3-linear/linear.csv). Replay only needs Python
(tested on 3.12). Each run needs a fresh output name.

```sh
python -m pip install rerun-sdk==0.47.0 numpy
python to_stage_rrd.py --input . --output xy-stage.rrd
python -m rerun rrd verify xy-stage.rrd
python -m rerun xy-stage.rrd
```

Use the elapsed timeline `since_axis0_start` to compare separate trials.
The converter expects 1 ms samples from −10 to +410 ms around the first
positive axis 0 command velocity, with a move from (0, 0) to (1000, 500).
The blue table follows simulated feedback. The X carriage carries the Y
table, so the child transform only needs Y. In Top view, compare the orange
command against the gray reference around 120 ms. The signed deviation
is (2Y − X) / √5 using command coordinates in the original position units.
This sketch does not model load dynamics or hardware accuracy.

For a numerical check, keep the RRD alongside the source CSVs. Install
`python -m pip install "rerun-sdk[catalog]==0.47.0"` and run
`python check_stage_rrd.py xy-stage.rrd`. The checker starts a temporary
loopback server and checks each timestamp, transform, point and deviation.

Optional web assets use the same geometry and CSVs. Install Pillow and
FFmpeg with libx264. Set `JP_FONT` to a suitable font file if Noto Sans CJK
Bold is unavailable at the default Linux path. Run `python stage_video.py --still`
for the WebP poster and `python stage_video.py` for the silent MP4. The 9 s
clip renders a sample every 2 ms at 30 fps with pauses at both ends.

## Inspection signals on a moving XY stage

Use Simulation only, with axes 0 and 1, AdvancedMotion and simulated output
byte 0 reserved for this test. No camera is required. Each mode traverses
the same rounded L path. Three ON/OFF pairs use bit 0 of byte 0 on the
first line. The time modes switch ON at 100, 150 and 200 ms for 10 ms each.
The distance modes switch ON at 200, 400 and 600 units for 40 units each.
The resulting pulse widths can differ. Compare rising edges.

To record the four inputs, build as above and run one case at a time in
an empty output directory. The example below uses the Linux setup under
[Without root](#without-root), from this folder with no previous CSVs.

```bash
sdk="$HOME/wmx3/opt/wmx3"
for mode in scan-time-slow scan-distance-slow scan-time-fast scan-distance-fast; do
    ./run-unprivileged.sh ./build/motion "$sdk" "$mode" "$mode.csv" || break
done
```

Alternatively download the four CSVs from the [inspection article](https://teko.tokyo/en/wmx3/examples/inspection/).
Run in this folder with those CSVs. Only Python is needed for replay.

```bash
python -m pip install rerun-sdk==0.47.0 numpy
python to_scan_rrd.py --input . --output inspection.rrd
python -m rerun rrd verify inspection.rrd
python -m rerun inspection.rrd
```

In Rerun, compare the two speed tabs at 350 ms on `elapsed`. Zero is the
last stationary cycle before the X command first becomes positive. The
recording keeps 0 to 800 ms and the raw cycle counter for each separate
run. The table follows simulated feedback. The orange dots show commanded
positions when the bit rises. White rings are the intended marks. At 4000
both rows of dots match. At 2000 the time mode triggers at 150, 250 and
350. The distance mode still triggers at 200, 400 and 600. These are
simulation results, with no measurement of camera latency or exposure.

With the optional catalog dependencies installed as above, run
`python check_scan_rrd.py inspection.rrd` to compare the transforms, signal
samples and all 12 trigger positions against the CSVs beside the recording.

## Sharp and rounded L-shaped corners

Use the same two-axis Simulation setup with AdvancedMotion. The two modes
queue the same L-shaped path with lookahead. The corner radius is 0 or 150.
Both use a path speed setting of 4000 and acceleration of 40000.

```powershell
.\build\motion.exe $sdk corner-stop corner-stop.csv
.\build\motion.exe $sdk corner-blend corner-blend.csv
python to_corner_rrd.py . corner-comparison.rrd
```

## Change a target during a move

Both modes start toward relative position 1000. After reading a command
position of at least 500, the sample uses OverridePos to change the absolute
target to the starting position plus 1500 or 650. The CSV marks the status
sample before the API call. The read cycle varies with Windows scheduling.

```powershell
.\build\motion.exe $sdk retarget-far retarget-far.csv
.\build\motion.exe $sdk retarget-near retarget-near.csv
python to_retarget_rrd.py . comparison.rrd
```

## Stop and issue a new position command

Start toward position 1000 and request Stop during cruise or deceleration
with explicit deceleration 20000. After a timed wait and an Idle check,
issue a new command to position 1400. The CSV marks the status reads
before Stop and StartPos.

```powershell
.\build\motion.exe $sdk stop-cruise stop-cruise.csv
.\build\motion.exe $sdk stop-decel stop-decel.csv
python to_stop_rrd.py . comparison.rrd
```

## Further comparisons in Simulation

Run each mode with a new CSV destination. The signal modes use simulated
output byte 0 bit 0 and restore its initial value when the session closes.
The limit modes temporarily select AxisLimit for axis 0.

| Case | Modes | Output names for Rerun |
| --- | --- | --- |
| override | retarget-close, retarget-passed | retarget-close.csv, retarget-passed.csv |
| zigzag | zigzag-long, zigzag-short | zigzag-long.csv, zigzag-short.csv |
| signal | signal-app, signal-engine | signal-app-1.csv, signal-engine-1.csv |
| limit | linear-free, linear-limit | linear-free.csv, linear-limit.csv |

Repeat the signal modes with a fresh filename for each trial. The Viewer
recording shows the first trial. Compare later trials using their CSVs.

```powershell
.\build\motion.exe $sdk retarget-close retarget-close.csv
.\build\motion.exe $sdk retarget-passed retarget-passed.csv
python to_followup_rrd.py override . override.rrd
```

## Pause, path append, two-axis wait, and corner outputs

Use the same Simulation and build setup. Run each mode with a fresh CSV
named after the mode, then convert the group with
`python to_followup_rrd.py <case> . <case>.rrd`.

| Case | Modes |
| --- | --- |
| pause | pause-cruise, pause-compare-cruise, pause-decel, pause-compare-decel |
| append | corner-blend, path-append, path-append-late |
| completion | completion |
| corner-output | output-sharp-1 through output-sharp-3, output-rounded-1 through output-rounded-3 |

For example: `.\build\motion.exe $sdk completion completion.csv`.
The corner-output modes each reserve one simulated output at a segment
distance: 850 or 970 in the first segment, or 120 in the second.

## Command sequencing in Simulation

Use a fresh CSV named after each mode. Convert each pair with
`python to_followup_rrd.py <case> . <case>.rrd`.

| Case | Modes |
| --- | --- |
| paused-target | pause-target-ahead, pause-target-behind |
| empty-buffer | path-append-late, path-append-idle |
| wait-reissue | completion, completion-reissue |
| path-restart-output | path-stop-before, path-stop-after |

The paused-target modes preserve the OverridePos and Resume return codes
in the CSV so the recorded behavior can be examined even when Resume fails.

## Cycle-level sequencing experiments

Use the Simulation setup with Event and IO modules enabled. Run each mode
with a new CSV named after the mode for the Viewer comparison.

| Converter case | Modes |
| --- | --- |
| trigger-registration | register-before, register-after, register-return |
| delayed-repeat | delayed-repeat-short, delayed-repeat-long |
| lookahead-speed-output | path-output-normal, path-output-slow, path-output-preset |
| concurrent-wait | wait-race-early, wait-race-edge, wait-race-late |

For example, run `.\build\motion.exe $sdk register-before register-before.csv`
and the other modes in the group, then run
`python to_followup_rrd.py trigger-registration . trigger-registration.rrd`.
Probe and wait markers are cycles observed by GetStatus. API return codes
are written as run-level CSV columns. For concurrent-wait, use new filenames
when repeating trials. The RRD shows the first trial for each condition.

## Trigger lifetime, buffer capacity, and stopping scope

Use the Simulation setup. Run each mode with a fresh CSV named after the mode,
then convert the pair with `python to_followup_rrd.py <case> . <case>.rrd`.

| Case | Modes |
| --- | --- |
| armed-return | armed-override, armed-stop |
| event-rearm | event-once, event-repeat |
| append-capacity | append-capacity-low, append-capacity-high |
| single-axis-stop | stop-paired-axis, stop-linear-axis |

The event modes use and restore simulated output byte 0 bit 0.
The capacity modes record the add result and remaining command counts before
and after the call. A nonzero add result is part of the captured comparison.
`before_probe` and `after_probe` mark status reads surrounding the primary API call.

## Double registration, stop timing, retries, and output conditions

Use Simulation. Run each mode with a new CSV named after the mode, then run
`python to_followup_rrd.py <case> . <case>.rrd`.

| Case | Modes |
| --- | --- |
| double-trigger | double-arm-ab, double-arm-ba |
| return-stop | return-stop-before, return-stop-after |
| append-retry | append-retry-early, append-retry-late |
| distance-time-output | distance-output-fast, time-output-fast, distance-output-slow, time-output-slow |

The retry CSV records the original append code and both retry codes.
Before/After markers correspond to status reads. Output modes use the
simulated output bit and restore its prior byte at shutdown.

## Inspect and summarize a recording

Keep `analysis_views.py` next to the three converters for single-axis, corner and linear comparisons.
On the Motion tab, scrub the elapsed timeline to move the orange command and blue feedback dots on the XY paths.
The single-axis plot shows signed command minus feedback. Measurements reports peak absolute and RMS error in position units.
The single-axis statistics include the entire CSV, including idle cycles. XY statistics use Euclidean distances during the plotted speed interval.

To recalculate statistics from the recorded values, install the optional catalog dependencies and run the reader locally.

```sh
python -m pip install 'rerun-sdk[catalog]==0.47.0'
python summarize_rrd.py comparison-states.rrd corner.rrd linear.rrd > metrics.csv
```

Pass the actual file paths. The reader opens a temporary loopback server for each recording.
It summarizes recorded scalar samples indexed by `cycle_counter` and pairs XY points only at matching cycles.
XY positions are stored with single precision, so the last digits may differ from the CSV calculation.
Use elapsed time to compare trials. Raw engine cycle numbers belong to individual trials.

## Dispensing and conveyor replays

Use Python 3.12 with `python -m pip install rerun-sdk==0.47.0 numpy`.
In this folder, run the commands below with the two corresponding CSVs.
For dispensing use `corner-stop.csv` and `corner-blend.csv` from the L-shaped
corner example above. For the conveyor use `sensor-stop-1000.csv` and
`sensor-stop-2000.csv` from the [virtual sensor experiment](../wmx3-motion-catalog/README.md#conveyor-stop-from-a-virtual-sensor).
The second argument is the CSV directory. Choose a fresh output filename.

```bash
python to_machine_rrd.py dispenser . dispenser.rrd
python -m rerun rrd verify dispenser.rrd
python -m rerun dispenser.rrd
python to_machine_rrd.py conveyor . conveyor.rrd
python -m rerun rrd verify conveyor.rrd
python -m rerun conveyor.rrd
```

The recorded timelines use `elapsed` to align independent runs. Use
`cycle_counter` only to inspect the original cycles of a single trial.
The converter expects continuous 1 ms data. Dispensing uses 0 to 600 ms
from the first positive X velocity. Compare the commanded path and speed
at 291 and 349 ms. The nozzle follows simulated feedback. The illustration
does not simulate adhesive. Conveyor playback uses −70 to +240 ms from the
input edge. The part and lamp illustrate feedback and the input signal.
