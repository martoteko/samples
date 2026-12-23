# WMX3 single-axis motion in simulation

This C++ sample compares absolute positioning, issuing a return after `Wait`, and arming the return on the engine's `AxisIdle` trigger. It checks the loaded platform before starting communication and requires Simulation as the only platform.

Use Windows, WMX3 3.7.0.0 Windows Edition with Simulation selected, and an x64 Visual Studio Developer PowerShell with the **Desktop development with C++** workload and Windows SDK installed. Stop any existing WMX3 communication session before running the sample.

```powershell
.\build.ps1
$sdk = 'C:\Program Files\SoftServo\WMX3'
.\build\motion.exe $sdk position position.csv
.\build\motion.exe $sdk wait wait.csv
.\build\motion.exe $sdk trigger trigger.csv
```

Pass `-Wmx3Sdk` to the build script if the SDK is elsewhere, and pass the same SDK path when running the executable. Keep the copied `IMDll.dll` beside the executable. Use new file names when repeating a run. An aborted capture can leave a `.partial` file for inspection.

The engine memory log supplies the cycle number, command and feedback positions, command velocity, and both operation state codes. Each trace starts relative to its own initial command position. The code checks for buffer overflow, missed cycles and the expected endpoint.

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
