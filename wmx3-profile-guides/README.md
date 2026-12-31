# Motion profile guides

This program records the measurements behind seven WMX3 feature guides:
[jerk-limited and Advanced-S](https://teko.tokyo/en/wmx3/features/jerk-profiles/),
[two-velocity, constant deceleration, and moving average](https://teko.tokyo/en/wmx3/features/two-velocity-and-moving-average/),
[changing a move and superimposing](https://teko.tokyo/en/wmx3/features/change-while-moving/),
[velocity control](https://teko.tokyo/en/wmx3/features/velocity-control/),
[torque control and limits](https://teko.tokyo/en/wmx3/features/torque-control/),
[switching control modes](https://teko.tokyo/en/wmx3/features/control-mode-switching/), and
[predicting a move](https://teko.tokyo/en/wmx3/features/motion-preview/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 virtual machine, 1 ms
communication cycle). Use a dedicated Simulation instance: the program turns
on and moves axis 0, and `superimpose`, `velocity`, and `torque` also use axis 1.
`predict` turns on and moves axes 0 to 2. The `segments` mode
changes the moving average setting of axis 0, and `change` changes its overtravel
setting. `velocity` changes the quick stop deceleration and the maximum torque limit,
and `torque` changes the torque limits and the maximum motor speed. They restore
these settings, except that `torque` writes the default values instead of the
previous ones. `switch` and `press` leave the closed loop parameters and the gear
ratio of axis 0 changed until the engine exits. All modes but `jerk` and `predict` switch an axis to velocity or torque mode for
some cases and return it to position mode.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 jerk
```

The second argument is a new directory for the CSV files. `jerk` takes about
100 seconds, `segments` about 60, `change` about 45, `superimpose` about 25,
`velocity` about 40, `torque` and `press` about 20, `predict` about 15, and `switch` about 30. Let the previous engine exit before the next run.

| Mode | What it records |
| --- | --- |
| `jerk` | Moving time and peak values for the ratio, limit, and fixed velocity profiles, short moves, rejected values, and `Stop` while speeding up |
| `segments` | Two-velocity moves by distance, constant deceleration toward a new target, moving average times, and the moving average setting of the axis |
| `change` | A new target, speed, acceleration, deceleration, jerk, or profile during a move, the three overtravel settings, and the states that accept a change |
| `superimpose` | A move added to a running one, stopping it, changing the target or speed during it, and one call for two axes |
| `velocity` | A conveyor that changes speed and reverses, run times with a command on the way, five ways to stop, the maximum torque limit after a run, and calls for two axes |
| `torque` | Torque commands with a ramp rate or a ramp time, commands on the way, the torque limits and the maximum motor speed of the axis, and calls for two axes |
| `switch` | Every function that switches between position, velocity, torque, and closed loop control, with and without a trigger and from the wrong state |
| `press` | An axis that approaches, presses on, and leaves a modeled workpiece, compared with positioning alone and with a contact trigger set too early |
| `predict` | The answers of every `Simulate` function for one axis, a line, and 2D and 3D paths, compared with the same commands on the engine |

`press` needs the motor model in `contact.hpp`, which exchanges commands and
feedback of axis 0 through I/O. While the engine is stopped, put
`../wmx3-motion-catalog/motor_model/simu_network.def` in place of the file in
`platform/simu`, and restore the original afterward. The program repeats a case
when the model falls two or more cycles behind.

```bash
D=/opt/wmx3/platform/simu/simu_network.def
sudo cp -n $D $D.bak && sudo cp ../wmx3-motion-catalog/motor_model/simu_network.def $D
sudo ./build/guides /opt/wmx3 run2 press
sudo cp $D.bak $D
```

Each `*-summary.csv` has one row for each case, and each `*-trace.csv` holds the
recordings shown in the guide. Speed-up recordings are cut at 320 cycles. `total_ms` counts the recorded
cycles, including the first one at velocity 0. Acceleration and jerk are
differences of the command velocity between cycles, so a profile that changes
acceleration at once shows a jerk that depends on the cycle time.

Cases with a command during a move depend on when the application calls it, so
they shift by a few cycles between runs. The program does not measure vibration. `torque`
records the command, not the actual torque.
