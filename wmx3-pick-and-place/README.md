# A pick-and-place device in simulation

One small device, built up over a series of articles on [teko.tokyo](https://teko.tokyo/en/wmx3/examples/pick-and-place-homing/). X carries a nozzle sideways and Z raises it. The nozzle holds a part by suction, and a sensor confirms it.

| File | Contents |
| --- | --- |
| `device.hpp` | The device: axis numbers, settings, and motion. It does not use any Simulation function |
| `simulated_sensors.hpp` | Plays the part of everything around the device: home and limit switches, suction, the part, and the operator |
| `recorder.hpp` | Records both axes, the inputs, and the outputs on every cycle and writes a CSV |
| `main.cpp` | The scenarios: where the nozzle starts, what goes wrong, and what the device is asked to do |
| `to_rrd.py` | 3D replay with Rerun |

One position unit is 1 mm. X is 0 at the left end. Z is 0 at the top, and a low nozzle has a negative position. Nothing stops a simulated axis that runs into a tray or a part. `to_rrd.py` calculates the overlap from their dimensions.

| Signal | Address |
| --- | --- |
| Suction | Output 0.0 |
| Call lamp | Output 0.1 |
| Part held (suction sensor) | Input 0.0 |
| Reset button | Input 0.1 |

## Build and run

Tested with WMX3 3.7.0.0 on Ubuntu 24.04 (x86_64, WSL2). Use a dedicated Simulation instance and stop other WMX3 programs first. The program refuses to run on any other platform, or when communication is already running. Home and limit settings of axes 0 and 1 stay changed until the engine exits. The program also writes output byte 0 and simulated input byte 0.

```bash
./build.sh /opt/wmx3
./build/pick_and_place /opt/wmx3 home-z-first home-z-first.csv
```

Each run records one scenario. Wait for the engine to exit before the next one, or `CreateDevice` can fail with error 1281.

### Part 1: homing

| Scenario | What happens |
| --- | --- |
| `home-together` | X and Z home at the same time, with the nozzle still inside the tray |
| `home-z-first` | Z homes first. X starts only after Z has found its home |
| `home-z-broken` | The home switch of Z never turns on. Z turns back at its limit switch and stops after 20 mm. X does not move |
| `home-z-broken-no-limit` | The same with the default `maxLSReverseDistance` of 0. Z comes down until the lower limit switch |
| `home-again` | `home-z-first`, and then homing once more from the home position |

The following scenarios home first and move above the right tray. The recording starts there.

### Part 2: one cycle

| Scenario | What happens |
| --- | --- |
| `cycle-sensor`, `cycle-sensor-slow` | Carries one part and waits for the suction sensor. The part is held after 80 ms, or 150 ms in `-slow` |
| `cycle-timer`, `cycle-timer-slow` | Waits 100 ms instead of looking at the sensor. `-slow` leaves the part behind and ends without an error |

### Part 3: overlapping moves

| Scenario | What happens |
| --- | --- |
| `overlap-20` to `overlap-80` | X starts when Z rises above -20, -40, -50, -60, -70, or -80 mm. The part overlaps the wall in `-70` and `-80` |
| `z-stops-distance` | X is reserved on the remaining distance of Z. Another connection stops Z halfway, and X starts |
| `z-stops-position` | X is reserved on the position of Z. X does not start |

### Part 4: recovery

| Scenario | What happens |
| --- | --- |
| `drop-unwatched` | The part falls on the way. The sensor is checked only when picking, so the cycle ends without an error and without a part |
| `drop-watched` | The sensor is watched all the way. The device stops, raises the nozzle, waits for reset, and starts over |
| `pick-empty` | There is no part to pick. The same recovery after 500 ms |

In the CSV, `x_command` and `x_feedback` are coordinates of the controller. `x_place` is the place on the machine, calculated from the encoder and the known start. `part_x` and `part_z` are the place of the top of the part, calculated from the nozzle and the sensor.

## Replay

```bash
python -m pip install rerun-sdk==0.47.0 numpy
python to_rrd.py homing . homing.rrd
python -m rerun homing.rrd
```

The recordings are `homing`, `cycle`, `overlap`, and `recovery`, one for each part. `RECORDINGS` in `to_rrd.py` lists the scenarios that each of them reads.
