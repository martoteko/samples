# WMX3 motion catalog in simulation

This C++ sample runs 50 small comparisons of WMX3 motion, synchronization, API buffer and event functions, and records every engine cycle. It checks the loaded platform before starting communication and requires Simulation as the only platform.

Use Windows, WMX3 3.7.0.0 Windows Edition with Simulation selected, and an x64 Visual Studio Developer PowerShell with the **Desktop development with C++** workload and Windows SDK installed. Stop any existing WMX3 communication session before running the sample.

```powershell
$sdk = 'C:\Program Files\SoftServo\WMX3_37u0'
.\build.ps1 -Wmx3Sdk $sdk
.\build\motion.exe $sdk logs trig-remdist trig-remtime
```

The program takes an output directory and one or more modes, and writes `<mode>.csv` for each. It never overwrites a CSV. Run it without arguments to list the modes. Keep the copied `IMDll.dll` beside the executable.

Convert the CSV files of one case to a Rerun recording:

```powershell
python -m pip install rerun-sdk==0.47.0
python to_rrd.py remaining-time-trigger logs remaining-time-trigger.rrd
```

## Files

- `harness.hpp`, `main.cpp`: communication session, memory log, API call markers and CSV output.
- `single_axis.cpp`: overrides, stops, profiles, jog, velocity mode, same-axis triggers and superposition.
- `multi_axis.cpp`: triggers from another axis, interpolation, synchronization and E-CAM.
- `engine.cpp`: PVT and PT, API buffer, events and planned velocity override.
- `to_rrd.py`: Rerun conversion.

Before each mode, the harness clears events, buffers and synchronization, restores the axis and system parameters read at startup, turns the servos on and returns axes 0 to 2 to position 0. At exit it also restores the first output byte and the home status, and turns the servos off.

The CSV holds command and feedback positions, command velocity and both operation state codes per axis, plus the first output byte. The `event` column marks the cycles read just before and just after an API call, with its return value. These reads bracket the call and do not give the exact cycle in which the engine applied it. The program fails on buffer overflow or missing cycles.

## Cases

| Case for `to_rrd.py` | Modes | Question |
| --- | --- | --- |
| `slowdown-override` | `vdown-acc20k-dec5k`, `vdown-acc5k-dec20k` | Does lowering speed during a move use acceleration or deceleration? |
| `acc-override-timing` | `acc-during-ramp`, `acc-during-cruise` | When does an acceleration override take effect? |
| `dec-override-braking` | `dec-softer`, `dec-harder` | Can an axis still hit its target if deceleration changes mid-brake? |
| `relative-target-base` | `overridemov-once`, `overridemov-twice`, `startmov-moving` | Is a mid-move "+200" counted from the position or the old target? |
| `idle-axis-commands` | `override-idle` | Which commands fail on an axis that is already at rest? |
| `paused-speed-override` | `paused-plain`, `paused-vel` | Does a paused axis stay still when you change its speed? |
| `paused-stop-start` | `paused-stop`, `paused-startpos` | Can a paused move resume after Stop or a new command? |
| `startpos-while-moving` | `startpos-moving-far`, `startpos-moving-back` | Does speed stay continuous when StartPos interrupts a move? |
| `starting-velocity` | `startv-0`, `startv-500`, `startpos-moving-startv` | Does a starting velocity slow down an axis that is already moving? |
| `override-burst` | `override-burst` | Do three back-to-back target overrides visit each target? |
| `stop-types` | `stop-normal`, `stop-quick`, `stop-timed` | How do Stop, ExecQuickStop and ExecTimedStop differ in distance? |
| `timed-stop-speed` | `stop-timed-v500`, `stop-timed`, `stop-timed-v2000` | What does speed change in a 100 ms ExecTimedStop? |
| `repeated-stop` | `stop-again-harder`, `stop-again-softer`, `stop-again-quick` | Does calling Stop again stop a braking axis sooner? |
| `commands-while-stopping` | `stopping-startpos`, `stopping-overridepos` | Can a new target cancel a stop that is in progress? |
| `emergency-stop-level` | `estop-final`, `estop-level1` | How do the Final and Level1 emergency stops differ? |
| `servo-off-moving` | `servo-off-moving` | What happens to a move when the servo turns off? |
| `tiny-move` | `zero-startpos` | Does commanding the current position ever show as moving? |
| `moving-average-profile` | `mat-20`, `mat-100`, `mat-200` | When does a longer moving average lower peak acceleration? |
| `jog-to-position` | `jog-startpos-ahead`, `jog-startpos-behind` | Can StartPos take over from a jog without stopping? |
| `stop-jog-at-position` | `jogstop-far`, `jogstop-near`, `jogstop-behind` | Does StopJogAtPos overshoot a target that is too close? |
| `position-to-jog` | `postojog-end0`, `postojog-end300` | How do you go from positioning to slow feed without stopping? |
| `velocity-mode` | `vel-in-position-mode`, `vel-in-velocity-mode` | Can the usual Stop halt an axis in velocity mode? |
| `same-axis-trigger` | `chain-idle`, `chain-remaining50`, `chain-remaining200` | Does blending the next move earlier always save time? |
| `idle-superimpose-wait` | `superimpose-idle` | Does Wait cover a superimposed move on an idle axis? |
| `repeated-superimpose` | `superimpose-twice` | Do two superimposed +200 moves add up to 400? |
| `simulate-position` | `simulate-trapezoidal`, `simulate-fraction`, `simulate-scurve`, `simulate-mat` | How many cycles separate SimulatePos from the real move? |
| `remaining-time-trigger` | `trig-remdist`, `trig-remdist-slow`, `trig-remtime`, `trig-remtime-slow` | Remaining distance or remaining time: which trigger survives a slowdown? |
| `paused-trigger-axis` | `trig-comptime-pause`, `trig-compdist-pause` | Where do elapsed time and distance triggers count from after a pause? |
| `stopped-trigger-axis` | `trig-lead-stopped-dist`, `trig-lead-stopped-comp`, `trig-idle-lead-dist`, `trig-idle-lead-comp` | Does a reserved axis keep waiting if its trigger axis stops? |
| `staggered-completion` | `stagger-time-0`, `stagger-time-100`, `stagger-dist-100` | What does a staggered completion trigger actually offset? |
| `same-time-limits` | `sametime-longer`, `sametime-paused` | What if the axis reserved for simultaneous completion takes longer? |
| `circular-axis-acceleration` | `circle-r200`, `circle-r50` | Can a small circle push axis acceleration beyond its setting? |
| `interpolation-pause` | `linear-pause-axis0`, `linear-pause-axis1` | Does pausing one axis distort a linear interpolation? |
| `interpolated-axis-commands` | `linear-startpos-axis1` | Can a single-axis command break into a linear interpolation? |
| `linear-override-type` | `linover-smoothing`, `linover-blending`, `linover-fastblending` | How does the override type change path speed when a line turns? |
| `interpolation-servo-off` | `linear-servo-off`, `paired-servo-off` | If one of two axes loses its servo, does the other stop? |
| `gear-change-moving` | `gearchange-a10000`, `gearchange-a2500` | After changing the gear ratio from 1 to 2, does position double too? |
| `sync-phase-mode` | `phase-absolute`, `phase-relative`, `phase-overlap` | Does calling a sync phase correction twice double the offset? |
| `sync-slave-servo-off` | `desync-noaction`, `desync-dec`, `desync-master-off` | If one synchronized axis loses its servo, does the other keep moving? |
| `sync-chain` | `sync-chain`, `sync-parallel` | Can a slave axis act as the master of another axis? |
| `sync-combine` | `combine-same`, `combine-opposite` | Does an axis that combines two others respect their limits? |
| `ecam-clutch` | `ecam-no-clutch`, `ecam-catchup` | Does the slave jump to the cam table position when E-CAM starts? |
| `ecam-type` | `ecam-over-normal`, `ecam-over-periodic`, `ecam-over-repeat` | What does the slave do when the master runs past the cam table? |
| `pvt-velocity` | `pvt-mid1000`, `pvt-mid0`, `pvt-mid2500`, `pt-points` | What changes if you alter only the point velocities in a PVT command? |
| `buffer-sleep` | `sleep-app`, `sleep-buffer`, `sleep-app-1ms`, `sleep-buffer-1ms` | Does Sleep(10) in the API buffer really take 10 cycles? |
| `buffer-flow` | `flow-true`, `flow-false` | Is an API buffer condition evaluated when recorded or when executed? |
| `buffer-halt` | `buffer-halt` | Does halting the API buffer stop a moving axis? |
| `buffer-stop-on-error` | `buffer-error-continue`, `buffer-error-stop` | Does an API buffer continue after an error partway through? |
| `event-reaction` | `evstart-engine`, `evstart-app`, `evstop-engine`, `evstop-app` | How much faster is an event than the application at position 500? |
| `planned-velocity` | `planned-forward`, `planned-return` | Do planned speed changes also apply on the return move? |
