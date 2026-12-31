# Digital and analog I/O, initial outputs, and user memory

This program records the measurements behind four WMX3 feature guides:
[digital I/O](https://teko.tokyo/en/wmx3/features/digital-io/),
[analog I/O](https://teko.tokyo/en/wmx3/features/analog-io/),
[initial outputs and the output mask](https://teko.tokyo/en/wmx3/features/initial-output-mask/), and
[user memory](https://teko.tokyo/en/wmx3/features/user-memory/).

Tested with WMX3 3.7.0.0 on Linux x86_64 (Ubuntu 24.04 virtual machine, 1 ms
communication cycle). Use a dedicated Simulation instance: the program
overwrites the first bytes of the input and output areas and of user memory,
and it stops and restarts communication.

## Build and run

```bash
./build.sh /opt/wmx3
./build/guides /opt/wmx3 run1 digital
```

The second argument is a new directory for the results. Run one mode at a
time, and let the previous engine exit before the next run.

| Mode | What it records |
| --- | --- |
| `digital` | Time per call, two outputs written separately and together, two writers on one byte, outputs across device and communication stops, and return values |
| `analog` | The same bytes read as every integer type, byte order, and neighboring channels |
| `initial` | Initial outputs step by step, and which writes the output mask blocks |
| `memory` | Reads with and without an update number, copy limits, direct access, and values across a communication restart |
| `leave`, `look` | Run `leave`, let the engine exit, then run `look` to see what a new engine starts with |
| `interrupts` | The interrupt ID assigned to an initial output byte |

`interrupts` needs a copy of the WMX3 directory with `NumOfInterrupt=2` in
`Module.ini` and `NumOfMaster=2` in the Simulation settings. The other modes
use the default configuration.

Call times and the counts of lost or mixed updates differ between runs.
They come from a virtual machine and do not describe a real controller.
