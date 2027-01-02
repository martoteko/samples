# A six-axis arm with the WMX3 Robot Option

This C++ sample moves a six-axis arm (Dobot CR3A) with the WMX3 Robot Option and records the command of the six joints in every engine cycle. It compares four ways to move the flange between two points that are 550 mm apart. It runs in Simulation only: it checks the loaded platform before it starts communication.

It also shows what happens to a line that the arm cannot finish, and how to find the stopping point before the move.

Articles:

- [Does the hand of a six-axis robot move straight when you give it only the destination?](https://teko.tokyo/en/wmx3/samples/robot-line/)
- [What happens when the straight line of a six-axis robot goes out of reach on the way?](https://teko.tokyo/en/wmx3/samples/robot-line-limit/)
- [Does a six-axis robot stop at the corner between two straight lines?](https://teko.tokyo/en/wmx3/samples/robot-corner/)
- [Can a six-axis robot and an XY stage start in the same cycle?](https://teko.tokyo/en/wmx3/samples/robot-stage/)

## What you need

- Ubuntu 24.04 (x86_64) with WMX3 3.7 for Linux and its Robot Option. [`setup-linux.sh`](../wmx3-single-axis/setup-linux.sh) installs both in `/opt/wmx3`.
- g++, and Python 3 with NumPy for the measurement
- `rerun-sdk==0.47.0` for the recording

The parameter files of the arm come from WMX R2, and its 3D model comes from another repository of Movensys. Neither is included here.

```bash
git clone https://github.com/movensys/wmx-r2.git
git -C wmx-r2 checkout ae97abcc2eea1bced7c870d0d37afe61568fa488
git clone https://github.com/movensys/movensys-manipulator.git
```

## Run

Stop any other WMX3 session first. Run as root, as for the other Linux samples. `P` is the folder with the two parameter files.

```bash
./build.sh
mkdir -p logs
P=wmx-r2/wmx_r2_package/example
build/robot /opt/wmx3 $P/cr3a_wmx_parameters_deg.xml $P/cr3a_robot_option_parameters.xml logs joints line line-s points
python3 measure.py logs/*.csv
python3 to_rrd.py logs movensys-manipulator robot-line.rrd
```

A run never overwrites a CSV file. `line.2` runs the mode `line` again and writes `line-2.csv`.

| Mode | Move from A to B |
| --- | --- |
| `joints` | `StartPTPPos` with the joint angles of B |
| `line` | Line motion, trapezoidal speed |
| `line-s` | Line motion, S-curve speed |
| `points` | 31 points on the line, converted to joint angles and sent as one spline |

These modes are used for the [feature guide](https://teko.tokyo/en/wmx3/features/robot-option/).

| Mode | What it does |
| --- | --- |
| `arc`, `cspline`, `bspline` | Other paths from A to B |
| `override`, `stop`, `pause` | Changes the speed of the line, stops it, or pauses and resumes it |
| `far` | Starts a line to a pose that the arm cannot reach |
| `second` | Sends a second line while the first one is running |
| `reach` | Shows that the result of the inverse kinematics depends on the present pose |
| `poses` | Shows the reported pose with a tool and a work coordinate |

## Lines that stop on the way

`out@200` runs the line `out` at 200 mm/s and writes `out-200.csv`. The acceleration reaches that speed in one second.

| Line | Flange |
| --- | --- |
| `out` | x 330, y 250 to 900, z 250 mm. Goes out of reach |
| `near` | x 115, y 300 to -300, z 300 mm. Joint 2 reaches the end of its range |
| `base` | x 140, y 300 to -300, z 300 mm. Joint 1 turns fast |
| `wrist` | x 350, y -330 to 30, z 350 mm, pointing to -Y. Joint 4 turns fast |

`+range` keeps line motions within 480 mm of the axis of joint 1. `+keepout` keeps them 100 mm away from it, but in WMX3 3.7.0.0 the line then ends with an error before it moves.

```bash
build/robot /opt/wmx3 $P/cr3a_wmx_parameters_deg.xml $P/cr3a_robot_option_parameters.xml logs out@200 out@200+range base@400 wrist@200
python3 check_line.py $P/cr3a_robot_option_parameters.xml logs/out-200.csv logs/base-400.csv logs/wrist-200.csv
python3 limits_to_rrd.py logs movensys-manipulator robot-line-limit.rrd
```

`check_line.py` follows a line in steps of 1 ms and compares the joints with the limits in the parameter file. Without CSV files, it looks for the highest speed at which each line passes.

## Around a corner

An L with legs of 150 and 300 mm, at 200 mm/s and 400 mm/s². `.2` at the end repeats a run.

| Mode | How it turns |
| --- | --- |
| `corner-wait` | Two line motions, the second one after `Wait` |
| `corner-3` | One C-spline through the start, the corner, and the end |
| `corner-sharp`, `corner-bspline` | One C-spline or B-spline with a point every 10 mm. `corner-sharp-30`: every 30 mm |
| `corner-round-20` | The C-spline with an arc of 20 mm at the corner, in 4 parts. `corner-round-10-16`: 10 mm in 16 parts. Points closer than about 1 mm made the hand run 159 mm past the corner without an error |
| `corner-overlap-500` | The second line starts 500 ms before the first one ends. The points are calculated here. Up to 500 ms |
| `corner-ptp` | Two PTP moves with `FastBlending`, the second one starts 300 ms before the first one ends |

```bash
build/robot /opt/wmx3 $P/cr3a_wmx_parameters_deg.xml $P/cr3a_robot_option_parameters.xml logs corner-wait corner-3 corner-sharp corner-ptp corner-overlap-500
python3 corner.py logs/corner-*.csv
python3 corner_to_rrd.py logs movensys-manipulator robot-corner.rrd
```

## With an XY stage

Axes 6 and 7 are an XY stage in mm. The hand and the stage move 300 mm in the same direction, at 200 mm/s and 400 mm/s².

| Mode | How the two start |
| --- | --- |
| `stage-calls` | `StartMotion`, then `StartLinearIntplPos` |
| `stage-event` | An event starts the stage when the motion of the robot starts |
| `stage-buffer` | Both calls in one API buffer |
| `stage-buffers` | Each call in its own API buffer, executed together. This does not guarantee the same cycle |
| `stage-spline` | One spline for all eight axes |

`-stop` stops both after about 1 s. `-x100` starts 100 moves of 20 mm (not for the spline). `ik` shows what the result of `CalcInverseKinematics` depends on.

```bash
build/robot /opt/wmx3 $P/cr3a_wmx_parameters_deg.xml $P/cr3a_robot_option_parameters.xml logs stage-event stage-event-stop stage-spline stage-buffers-x100 ik
python3 stage.py logs/stage-*.csv
python3 stage_to_rrd.py logs movensys-manipulator robot-stage.rrd
```

An electronic cam also keeps the two together. `cam-line` and `cam-circle` drive all eight axes with a virtual axis. In `cam-follow`, the Y axis of the stage drives the six joints, so the stage can take any command along Y. `-stop`, `-override`, and `-back` change the move on the way, `-past` leaves the table by 50 mm and comes back, and `@10` puts a point every 10 mm instead of 0.1 mm.

```bash
build/robot /opt/wmx3 $P/cr3a_wmx_parameters_deg.xml $P/cr3a_robot_option_parameters.xml logs cam-line cam-follow-stop cam-follow-override cam-follow-back
python3 cam.py logs/cam-*.csv
```

`to_paths.py` writes the positions of the five paths (`joints`, `line`, `arc`, `cspline`, `bspline`) into the small CSV file of the figure in the guide.

`measure.py` calculates the position of the flange from the joint angles by itself ([`kinematics.py`](../wmx3-r2/arm/kinematics.py)). It does not use the pose that WMX3 reports.

The values are commands in Simulation. They do not show how a real arm follows them.
