# A pick-and-place device in simulation

One small device, built up over a series of articles on [teko.tokyo](https://teko.tokyo/en/wmx3/examples/pick-and-place-homing/). X carries a nozzle sideways and Z raises it. This first part homes both axes in a safe order.

| File | Contents |
| --- | --- |
| `device.hpp` | The device: axis numbers, settings, and motion. It does not use any Simulation function |
| `simulated_sensors.hpp` | Plays the part of the home and limit switches, from the encoder position |
| `recorder.hpp` | Records both axes on every cycle and writes a CSV |
| `main.cpp` | The scenarios: where the nozzle starts, which switch is broken, and what the device is asked to do |
| `to_rrd.py` | 3D replay with Rerun |

One position unit is 1 mm. X is 0 at the left end. Z is 0 at the top, and a low nozzle has a negative position. The trays and the part exist only in `to_rrd.py`: nothing stops a simulated axis that runs into them.

## Build and run

Tested with WMX3 3.7.0.0 on Ubuntu 24.04 (x86_64, WSL2). Use a dedicated Simulation instance and stop other WMX3 programs first. The program refuses to run on any other platform, or when communication is already running. Home and limit settings of axes 0 and 1 stay changed until the engine exits.

```bash
./build.sh /opt/wmx3
./build/pick_and_place /opt/wmx3 home-z-first home-z-first.csv
```

Each run records one scenario. Wait for the engine to exit before the next one, or `CreateDevice` can fail with error 1281.

| Scenario | What happens |
| --- | --- |
| `home-together` | X and Z home at the same time, with the nozzle still inside the tray |
| `home-z-first` | Z homes first. X starts only after Z has found its home |
| `home-z-broken` | The home switch of Z never turns on. Z turns back at its limit switch and stops after 20 mm. X does not move |
| `home-z-broken-no-limit` | The same with the default `maxLSReverseDistance` of 0. Z comes down until the lower limit switch |
| `home-again` | `home-z-first`, and then homing once more from the home position |

In the CSV, `x_command` and `x_feedback` are coordinates of the controller. `x_place` is the place on the machine, calculated from the encoder and the known start.

## Replay

```bash
python -m pip install rerun-sdk==0.47.0 numpy
python to_rrd.py homing . homing.rrd
python -m rerun homing.rrd
```

`homing` reads the first four scenarios above.
