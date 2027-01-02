# WMX3 motion catalog in simulation

This C++ sample runs over 100 small comparisons of WMX3 motion, interpolation, synchronization, homing, compensation, buffer and event functions, and records every engine cycle. It checks the loaded platform before starting communication and requires Simulation as the only platform.
See [Simulink trajectory playback](simulink/README.md) for the `simulink` mode. It requires a validated `points.csv` in the output directory.


On Windows, use WMX3 3.7.0.0 Windows Edition with Simulation selected, and an x64 Visual Studio Developer PowerShell with the **Desktop development with C++** workload and Windows SDK installed. Stop any existing WMX3 communication session before running the sample.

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

## Software touch probe enable timing

The three `probe-arm-*` modes configure channel 0 while disabled and enable it near
command position 300 using `EnableSoftwareTouchProbe`. They compare input 0.0 low
at enable, already high and held, and already high with a new rising edge.
The CSVs for these modes include the logged input bit in the `input` column.
The event column records non-destructive latch checks and one final counter read.

```powershell
.\build\motion.exe $sdk logs probe-arm-low probe-arm-high probe-arm-reedge
python to_rrd.py touch-probe-arm logs touch-probe-arm.rrd
```

To check whether an unread capture survives disabling and re-enabling the
channel, run the control and toggle modes. Both apply rising edges near
positions 200 and 600 and read the counter once, after both edges.

```powershell
.\build\motion.exe $sdk logs probe-reenable-control probe-reenable-toggle
python to_rrd.py touch-probe-reenable logs touch-probe-reenable.rrd
```

## Position synchronous output pulse width

The `pso-width-*` modes compare 0, 3, and 8 ms minimum ON settings.
Both comparison points (505 and 510) are crossed at a constant speed of
1000, 5 ms apart. Count rising edges and consecutive ON frames in bit 0
of the CSV's `output` column.

```powershell
.\build\motion.exe $sdk logs pso-width-0 pso-width-3 pso-width-8
python to_rrd.py pso-pulse-width logs pso-pulse-width.rrd
```

## Moving one point of a spline

The `splinemove-*` modes run an arch of 11 points before (`-0`) and after its middle point is raised by 20 or 40.
`pointtime`, `totaltime` and `limited` use a C-spline with different timing methods, and `basis` uses a B-spline.
`to_spline_move_rrd.py` compares each run with its `-0` run. It prints the largest distance from the old path and
the largest distance at the same time for each segment, and writes the recording for a raise of 20.

```bash
./build/motion /opt/wmx3 logs splinemove-{pointtime,totaltime,limited,basis}-{0,20,40}
/opt/rerun-venv/bin/python to_spline_move_rrd.py logs spline-move-point.rrd
```

## Fractional pulses and end velocity

Run the normal trapezoid, the cycle-time-independent trapezoid, and the sampled
continuous trapezoid replayed through `CyclicBuffer`. The two sets request 0 and
300 at the endpoint. In each case the target position is 10 and the command
period is 1 ms. These modes look at a single move and do not queue a successor.

```powershell
.\build\motion.exe $sdk logs fraction-trapezoidal fraction-cti fraction-sampled fraction-trapezoidal-end300 fraction-cti-end300 fraction-sampled-end300
python to_fractional_pulse_rrd.py logs fractional-pulse.rrd
```

The recording overlays the three command trajectories. Velocity is read from
the command log. Acceleration and jerk are derived using backward differences
at 1 ms. The unprivileged Linux launcher below can run the same modes.

## Linux

The same source also builds on x86_64 Linux. Install WMX3 and the Rerun environment with [`setup-linux.sh`](../wmx3-single-axis/setup-linux.sh) of the single-axis sample, then run:

```bash
sudo ../wmx3-single-axis/setup-linux.sh
./build.sh
./build/motion /opt/wmx3 logs trig-remdist trig-remtime
/opt/rerun-venv/bin/python to_rrd.py remaining-time-trigger logs remaining-time-trigger.rrd
```

Without root, use `setup-linux.sh --unprivileged` and `run-unprivileged.sh` as described in the [single-axis README](../wmx3-single-axis/README.md#without-root).

It was tried on Ubuntu 24.04 with a kernel without PREEMPT_RT, in Simulation only. `CreateDevice` can occasionally fail with error 1281 when runs follow each other closely; run the command again.

The Linux engine of WMX3 3.7.0.0 can crash when a cyclic buffer is closed. The modes that use one are `cyclicquit-*` and `refill-*`: the three `cyclicquit-*` modes in sequence crashed it in 2 of 30 runs. A small program that only opens and closes the buffer crashes it too. The sample then exits with code 3. Run the modes that have no CSV yet again.

Some modes react to the motion from the application, so their exact cycles depend on thread scheduling and can differ between runs and platforms.

## Files

- `harness.hpp`, `main.cpp`: communication session, memory log, API call markers and CSV output.
- `single_axis.cpp`: overrides, stops, profiles, jog, velocity mode, same-axis triggers and superposition.
- `multi_axis.cpp`: triggers from another axis, interpolation, synchronization and E-CAM.
- `engine.cpp`: PVT and PT, API buffer, events and planned velocity override.
- `profiles.cpp`: overtravel prevention, end velocity, profile types and separate soft limits.
- `coordinates.cpp`: position values, single-turn axes, gear ratio, polarity, homing and compensation. Home and limit switches are simulated through `SimuApi`. The `homedog-*` modes turn the switch on between positions 100 and 300 from the application, about a cycle late. `homedog-hsoff-limited`, which limits the reverse distance to 50, has no Rerun case.
- `paths.cpp`: splines, helical, circular and path interpolation, and the output bit mask.
- `sync_cyclic.cpp`: sync groups, E-CAM and the cyclic buffer.
- `events_buffers.cpp`: software touch probe, PSO, events and API buffer channels.
- `slowdown.cpp`: motion slowdown factor. In the stop modes, `waitN` is the number of cycles between the position advancing to 500 and the call. `slowfactor-stop-4-wait0`, `-wait2`, `-wait3`, the `slowfactor-quickstop-*` modes and `slowfactor-zero`, which checks that 0 is rejected, have no Rerun case. The call can reach the engine a cycle late, so check the cycle in the CSV.
- `followups.cpp`: jerk ratio and sine profiles, VT and AT commands, time triggers under a slowdown factor, and a stop bit in user memory. `stopbit-event-2`, `-3` and `stopbit-app-2`, `-3` repeat the first run and have no Rerun case. The bit is set through a second `CreateDevice` connection in the same program.
- `waits_triggers.cpp`: `Wait` during homing and during a move that something ends partway, triggers whose reference axis changes its target, and `Sleep` in the API buffer under a slowdown factor. `trigtarget-time-1000`, `movewait-late-off`, `movewait-late-limit` and `movewait-refused` have no Rerun case. The `movewait-late-*` modes call `Wait` 100 ms after the axis has stopped.
- `practical.cpp`: acceleration shapes set by time, close path corners, a pause around a planned velocity change, long PVT data, homing past the switch, gantry homing, the lookahead sample distance, a single-turn E-CAM slave and two-stage limits. Home, limit and input switches are simulated from the application, about a cycle late. `acctime-scurve-200`, `twocorner-100-100`, `planpause-after`, `pvtlong-buffer4096`, which checks an error, and `sampledist-1` have no Rerun case.
- `setup_follow.cpp`: changing the target of a recorded move, waiting for two axes when one is stopped, a line followed by an arc, homing with a Z pulse, home shift and home position, HomeDone after servo off, arcs by radius, full circles, switching from velocity to position mode and timed jogs. The home switch and the Z pulse are simulated from the application, about a cycle late. `wait2-stop`, `wait2-alarm`, `fullcircle-through` and `jogtime-trapezoid`, which check return values, have no Rerun case.
- `speed_profiles.cpp`: zero and negative velocity overrides, equal-time moves, constant deceleration to a target, braking distance by profile type, and unequal acceleration and deceleration.
- `homing_more.cpp`: homing on a limit switch, two-stage homing, two axes homed together, compensation across a homing, and a 2D pitch error grid.
- `paths_more.cpp`: arcs through a point, groups of PVT axes, a speed for each path segment, the center of a rotary table, and resuming a path after Stop
- `coordination.cpp`: starting several axes in a row with and without `apiWaitUntilMotionStart`, remaining-time events on an idle axis, events that share an output, a time limit for an input wait in the API buffer, and homing a master that a slave follows. The input and the home switch are simulated from the application, about a cycle late. `startrow-app-nowait` has no Rerun case.
- `mid_motion.cpp`: reversing a jog, replacing or joining a linear interpolation while axes move, rewriting the coordinate of a slave, a short step in a spline, and an output with a fixed length.
- `motor_model.cpp`: a motor model on simulated axis 0 for stopping in torque mode, outputs compared with the feedback, and a closed loop. It needs `motor_model/simu_network.def`.
- `to_rrd.py`: Rerun conversion.
- `to_spline_move_rrd.py`: comparison and Rerun conversion for `splinemove-*`.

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
| `overtravel-mode` | `overtravel-close-disabled`, `overtravel-close-changedec`, `overtravel-close-changevel` | What does overtravel prevention change when the new target is too close? |
| `overtravel-behind` | `overtravel-behind-disabled`, `overtravel-behind-changedec`, `overtravel-behind-changevel` | Can the overtravel setting avoid the abrupt stop when the target is behind? |
| `end-velocity-next` | `endvel-no-next`, `endvel-next-early`, `endvel-next-late` | What happens after a move with an end velocity if the next command is late? |
| `scurve-jerk-limited` | `shape-long-trapezoidal`, `shape-long-scurve-avg10000`, `shape-long-scurve-avg5000`, `shape-long-jerklimited` | With the same peak acceleration, is S-curve or jerk-limited faster? |
| `scurve-short-move` | `shape-short-trapezoidal`, `shape-short-scurve-avg10000`, `shape-short-scurve-avg5000`, `shape-short-jerklimited` | How much peak speed does an S-curve cost on a short move? |
| `two-velocity-distance` | `twovel-1000`, `twovel-100`, `twovel-20`, `twovel-5` | Does a two-velocity profile cruise at 300 and then rise to 1000? |
| `time-acceleration-override` | `timeacc-to-600`, `timeacc-to-2000`, `timeacc-to-250`, `timeacc-short` | With acceleration set as a time, what happens to acceleration when speed changes? |
| `cycle-time-independent` | `fraction-trapezoidal`, `fraction-cti`, `fraction-trapezoidal-long`, `fraction-cti-long` | Why does the axis fall slightly short of the set speed? |
| `split-soft-limits` | `softsplit-positive-dec`, `softsplit-negative-slowdec`, `softsplit-negative-servooff` | Can soft limits stop differently in the positive and negative directions? |
| `set-position-moving` | `setpos-moving`, `setpos-paused`, `setpos-idle`, `setpos-slave` | Does calling SetCommandPos during a move shift the target? |
| `set-position-soft-limit` | `presetlimit-0`, `presetlimit-300`, `presetlimit-700` | Do software limits move when the current position is rewritten? |
| `single-turn-direction` | `turn-350to10`, `turn-350to10-linear`, `turn-180to0`, `turn-10to370` | Which way does a single-turn axis go from 350° to 10°? |
| `single-turn-half-turn` | `turn-0to179`, `turn-0to180`, `turn-0to181`, `turn-180to0` | Which direction does the axis choose at exactly half a turn? |
| `single-turn-jog-stop` | `turnjog-350`, `turnjog-205`, `turnjog-100`, `turnjog-810` | On which turn does StopJogAtPos stop a single-turn axis? |
| `gear-ratio-change` | `gear-idle`, `gear-moving` | What happens to the current position when the gear ratio changes? |
| `axis-polarity-limits` | `polarity-soft`, `polarity-ls-positive`, `polarity-ls-negative`, `polarity-ls-swapped` | Does reversing axis polarity also reverse the limits? |
| `stop-during-homing` | `homing-stop-search`, `homing-stop-shift` | What happens to HomeDone when homing is stopped partway? |
| `home-position-timing` | `homing-shift0`, `homing-shift100`, `homing-current` | In which cycle does position 0 take effect after homing? |
| `backlash-reversal` | `backlash-step`, `backlash-slope` | How many cycles does backlash compensation take at a reversal? |
| `pitch-error-moving` | `pitch-instant`, `pitch-catchup`, `pitch-prevent`, `pitch-prevent-stopped` | Does the position jump when pitch error compensation is enabled during a move? |
| `spline-timing` | `spline-total-time`, `spline-point-time`, `spline-vel-limit`, `spline-vel-limit-300` | Do splines through the same points follow the same path? |
| `spline-point-count` | `spline-circle-4`, `spline-circle-8`, `spline-circle-32` | Does adding spline points lower the acceleration? |
| `spline-basis-points` | `spline-total-time`, `spline-basis` | Does a spline always pass through the points you give it? |
| `helical-profile-type` | `helix-helical`, `helix-circular`, `helix-linear` | Which speed becomes 1000 in a helical interpolation? |
| `circular-override-type` | `arc-after-idle`, `arc-override-fast`, `arc-override-blend` | Does an arc commanded during another arc end in the same place? |
| `circular-end-mismatch` | `arc-end-match`, `arc-end-off`, `arc-end-side`, `arc-radius-small` | Is it an error when an arc’s center and end point disagree? |
| `linear-profile-calc-mode` | `linecalc-limit`, `linecalc-slowest`, `linecalc-farthest` | Are per-axis limits always respected in linear interpolation? |
| `path-velocity-multiplier` | `pathmult-zero`, `pathmult-resume`, `pathmult-range` | How do you restart a path after setting its speed multiplier to 0? |
| `path-rotation-corner` | `pathrot-default`, `pathrot-ignore`, `pathrot-smooth` | Does a path with a rotational axis always stop at corners? |
| `output-bit-mask` | `outmask-write` | Is writing to a masked output an error? |
| `sync-group-rejoin` | `rejoin-normal`, `rejoin-catchup`, `rejoin-toofar` | Does a slave axis catch up after its servo is turned back on? |
| `sync-group-servo-off` | `group-off-noaction`, `group-off-dec`, `group-off-linked` | Do all axes stop when one servo in a sync group turns off? |
| `sync-gear-zero` | `gearlow-zero`, `gearlow-tiny`, `gearlow-negative` | Can you stop only the slave by setting the sync gear ratio to 0? |
| `ecam-reverse` | `camreverse-normal`, `camreverse-periodic`, `camreverse-repeat` | Does an E-CAM slave retrace its path when the master reverses? |
| `ecam-stop-moving` | `camleave-stopecam`, `camleave-stop`, `camleave-quickstop` | Can you stop only the E-CAM slave while the master is moving? |
| `ecam-second-cam` | `campair-together`, `campair-late`, `campair-late-catchup` | Is a second E-CAM on the same master in phase if you start it later? |
| `ecam-point-count` | `campoints-9`, `campoints-41`, `campoints-401` | Does a coarse E-CAM table make the slave speed jump? |
| `cyclic-buffer-refill` | `refill-intime`, `refill-late`, `refill-late-maxacc` | What happens to the axis if you refill a cyclic buffer too late? |
| `cyclic-buffer-abort` | `cyclicquit-abort`, `cyclicquit-quickstop`, `cyclicquit-stop` | Does aborting a cyclic buffer decelerate the axis? |
| `touch-probe-latch` | `probe-v1000`, `probe-v2000`, `probe-v5000` | How far is a software touch probe position from the moment of the signal? |
| `touch-probe-mode` | `probe-first`, `probe-last`, `probe-first-read` | Does a second touch probe signal overwrite the first position? |
| `pso-speed` | `pso-v2000`, `pso-v9000`, `pso-v20000` | Does position synchronous output lose pulses at higher speed? |
| `pso-return` | `pso-return-700`, `pso-return-500` | Does position synchronous output also fire on the way back? |
| `event-options` | `evopt-none`, `evopt-disable`, `evopt-single` | What is the difference between singleShot and disableAfterActivate? |
| `event-order` | `evid-plus1-minus2`, `evid-plus2-minus1`, `evid-plus2-minus1-late` | Two events trigger in the same cycle. Which move wins? |
| `event-retry` | `evchain-stop`, `evchain-return` | Is a move event lost if it triggers while the axis is stopping? |
| `trigger-events-logic` | `trigev-or`, `trigev-and`, `trigev-and-first`, `trigev-and-missed` | Are multiple trigger conditions combined with AND or OR? |
| `buffer-rewind-running` | `rewind-block0`, `rewind-block2`, `rewind-halted` | What happens to a moving axis when a running API buffer is rewound? |
| `buffer-auto-rewind` | `loop-auto`, `loop-flat`, `loop-app` | Does automatic rewind of an API buffer pause between loops? |
| `buffer-two-channels` | `twobuf-tie`, `twobuf-late` | Two API buffers command the same axis at once. Which one wins? |
| `buffer-wait-deceleration` | `bufwait-idle`, `bufwait-dec`, `bufwait-dec-slowed` | How much earlier can the next axis start by waiting for deceleration? |
| `slowdown-factor` | `slowfactor-1`, `slowfactor-2`, `slowfactor-4` | Does a motion slowdown factor of 2 halve the command velocity? |
| `slowdown-factor-change` | `slowfactor-change`, `slowfactor-overridevel` | How does a slowdown factor differ from a velocity override during a move? |
| `slowdown-factor-stop` | `slowfactor-stop-1`, `slowfactor-stop-2-wait0`, `slowfactor-stop-2-wait1`, `slowfactor-stop-4-wait1` | Does a slowed axis still decelerate when it is stopped? |
| `homing-switch-on` | `homedog-hs-from-off`, `homedog-hs-from-on`, `homedog-hsoff-from-off`, `homedog-hsoff-from-on` | How do HS and HSOff move when homing starts with the home switch on? |
| `user-memory-stop-bit` | `stopbit-event-1`, `stopbit-app-1`, `stopbit-preset`, `stopbit-guard` | Does a stop bit that stays set also stop the next move? |
| `vt-at-end` | `vt-return`, `vt-return-zero`, `at-left`, `at-balanced` | Do VT and AT commands decelerate to a stop at the last point? |
| `jerk-ratio-time` | `jratio-0`, `jratio-50`, `jratio-100`, `jratio-50-acc7500` | Does a higher jerk ratio make the move longer? |
| `sine-profile` | `sine-trapezoidal`, `sine-sine`, `sine-scurve-avg5000` | How much slower is a sine profile than a trapezoidal one? |
| `slowdown-time-trigger` | `slowtrig-comptime-1`, `slowtrig-comptime-2`, `slowtrig-remtime-1`, `slowtrig-remtime-2` | Does a slowdown factor stretch the time of a time trigger? |
| `wait-homing-result` | `homewait-done`, `homewait-stopped`, `homewait-error` | Can the return value of Wait tell whether homing succeeded? |
| `wait-move-zero` | `movewait-done`, `movewait-stop`, `movewait-estop`, `movewait-late-on` | Which interrupted moves still make Wait return 0? |
| `wait-move-error` | `movewait-servooff`, `movewait-alarm`, `movewait-limit` | Which interrupted moves make Wait return an error? |
| `trigger-target-change` | `trigtarget-dist-1000`, `trigtarget-dist-1500`, `trigtarget-dist-600`, `trigtarget-time-1500`, `trigtarget-time-600` | Does a reserved trigger follow when its reference axis changes its target? |
| `slowdown-buffer-sleep` | `slowsleep-1`, `slowsleep-2` | Does a slowdown factor stretch Sleep in the API buffer? |
| `acceleration-time-shape` | `acctime-trapezoid`, `acctime-parabolic`, `acctime-sine`, `acctime-scurve` | With the same acceleration time, how does the peak acceleration depend on the profile? |
| `two-close-corners` | `twocorner-30-30`, `twocorner-50-50`, `twocorner-80-80`, `twocorner-20-80` | What happens when the smoothing radii of two close corners do not fit between them? |
| `pause-planned-velocity` | `planpause-plain`, `planpause-before`, `planpause-across`, `planpause-restore` | Does a planned velocity change survive a pause just before its position? |
| `long-pvt-points` | `pvtlong-additional`, `pvtlong-split` | How do you run more PVT points than one command holds without stopping? |
| `homing-limit-on` | `homelimit-from-0`, `homelimit-from-350`, `homelimit-from-450`, `homelimit-from-450-max100` | Can homing find the home switch when it starts past the switch or on the limit switch? |
| `gantry-home-switches` | `gantry-same`, `gantry-each`, `gantry-master-only`, `gantry-retain` | What happens in gantry homing when the two home switches turn on at different positions? |
| `lookahead-sample-distance` | `sampledist-0`, `sampledist-100`, `sampledist-20`, `sampledist-5` | Why does a lookahead path not reach the acceleration you set? |
| `ecam-single-turn` | `camturn-linear`, `camturn-single`, `camturn-single-middle` | Which way does a single-turn E-CAM slave turn between two table points? |
| `near-external-limit` | `twolimit-v800`, `twolimit-v1500`, `twolimit-v1500-near`, `twolimit-v1500-external` | How far does an axis go with a near limit switch and an external limit switch? |
| `recorded-target` | `dynbuf-startpos`, `dynbuf-none`, `dynbuf-before`, `dynbuf-after` | Can the target of a move already recorded in the API buffer be changed? |
| `two-axis-wait-error` | `wait2-done`, `wait2-servooff`, `wait2-servooff-axis1`, `wait2-servooff-axis1-first` | When does Wait for two axes return if one of them loses its servo? |
| `line-to-arc` | `linearc-wait`, `linearc-buffer`, `linearc-path`, `linearc-path-v500` | How do you run a line into an arc without stopping at the joint? |
| `homing-z-pulse` | `homez-hs-200`, `homez-hs-206`, `homez-z-200`, `homez-z-206`, `homez-z-228`, `homez-z-232` | Does a Z pulse remove the variation of the home switch? |
| `home-shift-position` | `homeshift-none`, `homeshift-shift50`, `homeshift-position50`, `homeshift-both` | What is the difference between homeShiftDistance and homePosition? |
| `servo-off-home-done` | `homekeep-keep`, `homekeep-clear` | Does an axis have to be homed again after its servo was off? |
| `arc-radius-sign` | `arcradius-cw`, `arcradius-ccw`, `arcradius-cw-minus`, `arcradius-ccw-minus` | Which of the possible arcs does a radius and an end point select? |
| `full-circle` | `fullcircle-center-end`, `fullcircle-center-near`, `fullcircle-center-over`, `fullcircle-length` | Does an arc whose end is its start make a full circle? |
| `velocity-to-position` | `veltopos-stop`, `veltopos-direct`, `veltopos-near` | How do you go from velocity mode to a position without stopping? |
| `jog-run-time` | `jogtime-300`, `jogtime-300-acc200`, `jogtime-50`, `jogtime-stop` | Does the run time of a jog include acceleration and deceleration? |
| `override-velocity-zero` | `ovzero-pos-zero`, `ovzero-pos-negative`, `ovzero-jog-zero`, `ovzero-jog-negative`, `ovzero-vel-zero`, `ovzero-vel-negative` | Does OverrideVel with zero or a negative velocity stop or reverse the axis? |
| `same-duration-moves` | `equaltime-trapezoidal-50`, `equaltime-trapezoidal-800`, `equaltime-parabolic-50`, `equaltime-parabolic-200`, `equaltime-parabolic-800`, `equaltime-parabolic-800-jerk1` | How do you make moves of different lengths always take the same time? |
| `constant-deceleration` | `constdec-trapezoidal-800`, `constdec-v0-800`, `constdec-v400-800`, `constdec-v600-800`, `constdec-trapezoidal-1800`, `constdec-v0-1800` | How do you stop as gently as possible, using all of the remaining distance? |
| `profile-braking-distance` | `brake-stop-trapezoidal`, `brake-stop-scurve`, `brake-stop-jerklimited`, `brake-near-trapezoidal`, `brake-near-scurve`, `brake-near-jerklimited` | Does an S-curve or jerk-limited profile stop in the same distance as a trapezoidal one? |
| `softer-deceleration-time` | `asym-equal-50`, `asym-softdec-50`, `asym-balanced-50`, `asym-equal-400`, `asym-softdec-400`, `asym-balanced-400` | Can you soften only the final deceleration without making the move longer? |
| `homing-limit-switch-only` | `lshome-basic`, `lshome-none`, `lshome-shift`, `lshome-from-on`, `lshome-near-dec`, `lshome-near-none` | How do you home an axis with only a limit switch and no home switch? |
| `homing-two-stage-speed` | `hshs-hs-100`, `hshs-hs-1000`, `hshs-hshs-50`, `hshs-hshs-200` | Does faster homing shift the origin? |
| `homing-two-axes-failure` | `twohome-both`, `twohome-early`, `twohome-late` | If you home two axes together and one fails, what happens to the other? |
| `homing-disables-compensation` | `comphome-pitch`, `comphome-pitch-again`, `comphome-backlash`, `comphome-grid` | Does pitch error compensation stay on when you home again? |
| `pitch-error-2d-outside-grid` | `grid2d-drop0`, `grid2d-drop100` | What compensation do you get outside the grid of a 2D pitch error table? |
| `arc-through-point` | `arcthru-true`, `arcthru-off90`, `arcthru-off45`, `arcthru-off5`, `arcthru-swapped` | Where should the through point of an arc be to keep its shape? |
| `pvt-group-stop` | `pvtgroup-separate`, `pvtgroup-group`, `pvtgroup-off-separate`, `pvtgroup-off-group`, `pvtgroup-stop-separate`, `pvtgroup-stop-group` | If one of two axes running PVT stops, does the other stop too? |
| `path-segment-speed` | `pathseg-end0`, `pathseg-end300`, `pathseg-end1000`, `pathseg-const` | When part of a path is slower, does the axis slow down before it or inside it? |
| `rotation-center-range` | `rotcenter-off`, `rotcenter-corner`, `rotcenter-middle`, `rotcenter-start`, `rotcenter-far` | Do the XY axes leave the path when it is interpolated with a rotary table? |
| `path-stop-resume` | `pathresume-continue`, `pathresume-back`, `pathresume-point`, `pathresume-returned`, `pathresume-moved` | After stopping partway along a path, can you resume the rest of it? |
| `start-one-cycle-apart` | `startrow-buffer`, `startrow-buffer-nowait`, `startrow-array`, `startrow-app`, `startrow-override`, `startrow-override-nowait` | Why do three axes start one cycle apart when StartPos is called for each? |
| `remaining-time-event-idle` | `remevent-default`, `remevent-noidle`, `remevent-moving`, `remevent-once`, `remevent-once-noidle` | Does an event set for 100 ms before the end of a move also fire on an idle axis? |
| `output-window-overlap` | `samebit-windows`, `samebit-merged`, `samebit-on-last`, `samebit-off-last` | If one output is on in two position windows, does it drop where they overlap? |
| `buffer-wait-timeout` | `waitlimit-none`, `waitlimit-arrives`, `waitlimit-late`, `waitlimit-again`, `waitlimit-again-kept` | How do you add a timeout to an input wait in the API buffer? |
| `homing-synced-master` | `synchome-home`, `synchome-home-keep`, `synchome-setpos` | What happens to the slave coordinate when you home the master while synchronized? |
| `jog-reverse-direct` | `revjog-direct`, `revjog-stop`, `revjog-dec2500`, `revjog-stop-dec2500`, `revjog-acc2500`, `revjog-velocity` | Do you have to stop a jog before reversing it? |
| `linear-override-two-axes` | `linsub-fastblending`, `linsub-smoothing`, `linsub-blending`, `linsub-all` | If you give two of three interpolated axes a new target, what happens to the third? |
| `linear-join-moving-axis` | `linjoin-pos`, `linjoin-jog`, `linjoin-stop`, `linjoin-linear` | Can an axis that is moving with StartPos join a linear interpolation? |
| `sync-rewrite-slave-position` | `slavepos-default`, `slavepos-match`, `slavepos-released` | Why does the slave coordinate become 100 when you set it to 0 while synchronized? |
| `spline-short-step` | `splinestep-none`, `splinestep-middle`, `splinestep-near`, `splinestep-gradual`, `splinestep-even` | Why does a spline bulge on the straight part before a small step? |
| `output-fixed-time` | `pulse100-timed-1000`, `pulse100-timed-4000`, `pulse100-timed-near`, `pulse100-window-1000`, `pulse100-window-4000`, `pulse100-window-near` | How do you turn on an output for exactly 100 ms after passing a position? |
| `torque-mode-stop` | `trqstop-stoptrq`, `trqstop-wrong`, `trqstop-vel0`, `trqstop-vel0-dec2500`, `trqstop-vel0-coarse` | Does StopTrq stop an axis in torque mode? |
| `pso-command-feedback` | `psolag-1000`, `psolag-2000`, `psolag-3000`, `psolag-3000-fast` | Should a position synchronized output compare the command or the feedback? |
| `closed-loop-offset` | `cloop-p005`, `cloop-p02`, `cloop-p005-i02`, `cloop-p005-offset`, `cloop-load-offset`, `cloop-load-i02` | Why does a closed loop with only a proportional gain not reach its setpoint? |

### Experiments with a motor model

The last three rows need a motor. `motor_model.cpp` calculates a simple motor and drive in every cycle and returns its position,
velocity and torque as the feedback of axis 0. The Simulation platform exchanges them through I/O bytes 200-211 when it is
set up with `motor_model/simu_network.def`. Replace the file while the engine is stopped, and put the original back afterwards:

```bash
sudo cp -n /opt/wmx3/platform/simu/simu_network.def /opt/wmx3/platform/simu/simu_network.def.bak
sudo cp motor_model/simu_network.def /opt/wmx3/platform/simu/
sudo ./build/motion /opt/wmx3 logs trqstop-stoptrq
sudo cp /opt/wmx3/platform/simu/simu_network.def.bak /opt/wmx3/platform/simu/simu_network.def
```

A trial fails if the model falls two or more cycles behind. Run the mode again in that case. On a virtual machine that has just
started, wait about a minute first.

The Signals tab compares trials on elapsed time. Open a trial's tab for a table indexed by its own engine cycle counter.
Measurements lists each input file, cycle period, cycle range and row count.

## Conveyor stop from a virtual sensor

Reserve simulated input 0.0. Use an isolated Simulation session only. The
two modes in `coordination.cpp` register an input event to request a normal
`StopSingleAxis` on axis 0. They start a move to 1500 at speed 1000 or 2000,
with acceleration and deceleration 10000. When the application sees a
command position of at least 500, it injects input 0.0 with `SetInBit`.
The host scheduling and input propagation can change the position at which
the logged input rises. Use the edge in the log as the origin for each run.

After building on Linux, use the unprivileged setup described above.

```bash
sdk="$HOME/wmx3/opt/wmx3"
../wmx3-single-axis/run-unprivileged.sh ./build/motion "$sdk" logs sensor-stop-1000 sensor-stop-2000
python -m pip install rerun-sdk==0.47.0 numpy
python ../wmx3-single-axis/to_machine_rrd.py conveyor logs conveyor.rrd
python -m rerun conveyor.rrd
```

Use a fresh output folder for the CSVs and a new recording name on each
run. The replay uses the input edge at 0 ms. Watch the velocity at +1 ms
and compare the first zero-speed positions. The plotted speeds are commands.
The 3D part follows feedback relative to its own position at detection.
These tests do not model mechanical slip or physical sensor latency.
Do not use them to size a safety zone or design emergency stops.
