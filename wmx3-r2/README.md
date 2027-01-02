# WMX R2 (ROS 2) in Simulation

This package sends ROS 2 commands to the [WMX R2](https://github.com/movensys/wmx-r2) nodes and records axes 0 and 1 in every engine cycle with the WMX3 memory log. It has twenty-one experiments: two arms that mirror each other and an arm that works with an XY table (`sync/`), a reaction like that of a person, which slows down first and keeps looking for a better way (`arm/reflex_box.py`), a box that moves toward the arm (`arm/moving_box.py`), a box that the arm goes around without a stop (`arm/dodge_box.py`), a sphere with bumps (`arm/bumpy_sphere.py`), a path that is corrected with a distance sensor (`arm/follow_sphere.py`), a new destination without a stop (`arm/redirect_arm.py`), an output that switches at chosen places of a trajectory (`arm/dispense_sphere.py`), a trajectory on a busy computer (`arm/busy_sphere.py`), a tool that traces a sphere along its normal (`arm/trace_sphere.py`), a box above another one (`arm/two_boxes.py`), a box that appears while the arm is moving (`arm/sudden_box.py`), the same arm moving around a box with MoveIt 2 (`arm/avoid_box.py`), a six-axis arm shown in 3D (`arm/`), a move sent with the `ros2` command line, a service that moves two axes, the time stamp of `cmd_vel`, the first point of a trajectory, a goal that is stopped midway, and the goal after a servo-off.

It runs in **Simulation only** and refuses any other platform. Stop any other WMX3 session first.

## Setup without Docker

Tried on Ubuntu 24.04 (x86_64), a kernel without PREEMPT_RT, WMX3 3.7.0.0, ROS 2 Jazzy, and WMX R2 at commit `ae97abc`.

1. Install WMX3: `sudo ../wmx3-single-axis/setup-linux.sh`
2. Add the ROS 2 apt source as described in the [ROS 2 documentation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then install the packages:

```bash
sudo apt-get install -y --no-install-recommends \
  ros-jazzy-ros-base ros-jazzy-ros2launch ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
  ros-jazzy-topic-tools ros-jazzy-ros-testing ros-jazzy-ros2cli-common-extensions \
  python3-colcon-common-extensions
```

3. Build a workspace that holds WMX R2 and this directory:

```bash
mkdir -p ~/ws/src
git clone https://github.com/movensys/wmx-r2 ~/ws/src/wmx-r2
git -C ~/ws/src/wmx-r2 checkout ae97abcc2eea1bced7c870d0d37afe61568fa488
ln -s "$PWD" ~/ws/src/wmx3-r2
cd ~/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select wmx_r2_message wmx_r2_package wmx_r2_observe
```

WMX3 is installed in Simulation by `setup-linux.sh`. The launch files start the engine, so do not start it yourself.

## Run

Start the launch file in one terminal and wait until the nodes report `activate done`:

```bash
source env.sh
./launch.sh arm     # or: diff, general
```

Run the modes in another terminal. The program never overwrites a CSV:

```bash
source env.sh
ros2 run wmx_r2_observe observe logs 1 goal-complete goal-stopped
```

`1` is the run number added to the file name. End the launch file with Ctrl+C and wait until `pgrep wmx3_engine` prints nothing before starting another one. A second launch on top of an engine that is still shutting down gave results that made no sense.

| Launch | Modes | What is compared |
| --- | --- | --- |
| `general` | `service-pos` `api-pos` | `/wmx/axes/start_pos` for two axes, and one `StartPos` call for two axes |
| `general` | `terminal-pos` `api-one` | a move of axis 0 that you send from another terminal, and the same move with one `StartPos` call |
| `diff` | `stamp-now` `stamp-zero` `stamp-ahead-1000` `stamp-ahead-3000` `stamp-behind-220` `stamp-behind-500` | the header stamp of `/cmd_vel_safe`, shifted by the number of milliseconds; the publisher falls silent after two seconds |
| `diff` | `stop-message` | a zero velocity as the last message |
| `arm` | `first-current` `first-missing` `first-stale` `first-fresh` | the first point of the trajectory |
| `arm` | `two-points` `one-point` | trajectories with fewer than three points |
| `arm` | `goal-complete` `goal-wide` | a goal that runs to the end, with an in-position width of 0.001 and 1000 |
| `arm` | `goal-stopped` `goal-canceled` `goal-servo-off` | `/wmx/axes/stop`, a cancel request, and servo-off halfway through the goal |
| `arm` | `goal-second` | a second goal sent halfway through the first |
| `arm` | `next-after-stop` `next-after-servo-off` | the same goal again after a servo-off, with and without a stop before it |

`terminal-pos` sends nothing. It waits up to 60 seconds for you to move axis 0:

```bash
source env.sh
ros2 service call /wmx/axes/start_pos wmx_r2_message/srv/StartAxesPose \
  "{axis: [0], target: [1000.0], velocity: [1000.0], acc: [10000.0], dec: [10000.0]}"
```

`send_goal.sh` sends a trajectory from the command line while `arm` is running: `./send_goal.sh 0.0 0.5 1.0` moves joint1 from 0 to 1 rad in four seconds. The first number has to be the current position. Ctrl+C cancels the goal.

**Restart the launch file after `goal-servo-off` and `next-after-servo-off`.** They leave the engine in a state where a spline command no longer moves the axes.

## The arm in 3D

`arm/` moves a Dobot CR3A from Python: from upright to A, from A to B with only the joint angles, back to A with the flange in a straight line, and upright again. Start `./launch.sh arm`, then use two more terminals. The arm has to be upright at the start (all joints at 0), as it is after a launch.

```bash
source env.sh
python3 arm/record_joints.py arm.csv
```

```bash
source env.sh
python3 arm/move_arm.py
```

The recorder waits for the first motion and ends two seconds after the last one. It writes the time in seconds and `/joint_states`, the joint angles in radians, about 100 times per second.

`arm_to_rrd.py` turns the CSV into a Rerun recording with a 3D model. The model is in [movensys-manipulator](https://github.com/movensys/movensys-manipulator) (MIT License), which we used at commit `2950c6b`:

```bash
git clone https://github.com/movensys/movensys-manipulator
/opt/rerun-venv/bin/python arm/arm_to_rrd.py arm.csv movensys-manipulator arm.rrd
```

The joint origins and limits in `arm/kinematics.py` come from the same model. Nothing in these programs checks for collisions, and the example parameters of WMX R2 leave the software limits off. **Do not use them on a real robot.**

In three runs, the flange left the straight line by up to 99.7 mm with only the joint angles, and by less than 0.1 mm with 31 calculated points. `python3 arm/move_arm.py 5` uses 5 points on the line instead of 31. In three runs each, 3, 5, 7 and 11 points left the line by up to 11.0, 4.4, 1.1 and 0.15 mm, and 31 and 61 points by less than 0.01 mm.

### Smoothness

The second and third arguments of `move_arm.py` are the number of points for the move by joint angles (3) and the seconds between A and B (3.0). `record_cycles` is a C++ program that is built together with `observe`. It writes the commanded position [rad] and velocity [rad/s] of the six joints in every engine cycle, because `/joint_states` is too coarse for accelerations. Start it before the arm, in place of `record_joints.py`:

```bash
ros2 run wmx_r2_observe record_cycles cycles-3.csv     # then: python3 arm/move_arm.py 31 3
ros2 run wmx_r2_observe record_cycles cycles-31.csv    # then: python3 arm/move_arm.py 31 31
/opt/rerun-venv/bin/python arm/cycles_to_rrd.py cycles-3.csv cycles-31.csv smoothness.rrd
```

With 3 points the acceleration jumps from 0 to 0.94 rad/s² when the move starts, and back when it ends. With 31 points it starts and ends near 0. At `31 31 1.5`, half the time, the joints reach 5.9 rad/s² and WMX R2 reports no error.

## An arm with an XY table, and two arms (`sync/`)

`sync/` adds axes next to the arm. **Simulation only: nothing checks for collisions.** `make_config.py` writes the configuration from the CR3A example of WMX R2, and `sync.launch.py` starts it.

| Kind | Axes | Trajectory controllers |
| --- | --- | --- |
| `table` | arm 0-5, XY table 6-7 [m] | one for 8 axes |
| `table-split` | the same | one for the arm, one for the table |
| `table-nine` | nine axes | one, which WMX R2 refuses ("the SDK allows 8 spline dimensions") |
| `twin` | arm 0-5, arm 6-11 | two that start in the same cycle |
| `twin-free` | the same | two without the common start |

`table` and `table-nine` run with WMX R2 as it is. The others need `sync/wmx-r2-sync.patch`, because the controller always uses spline channel 0. Keep the changed WMX R2 in a workspace of its own:

```bash
mkdir -p ~/ws-sync/src
git clone https://github.com/movensys/wmx-r2 ~/ws-sync/src/wmx-r2
git -C ~/ws-sync/src/wmx-r2 checkout ae97abcc2eea1bced7c870d0d37afe61568fa488
git -C ~/ws-sync/src/wmx-r2 apply "$PWD/sync/wmx-r2-sync.patch"
ln -s "$PWD" ~/ws-sync/src/wmx3-r2
cd ~/ws-sync
source /opt/ros/jazzy/setup.bash
colcon build --packages-select wmx_r2_message wmx_r2_package wmx_r2_observe
```

The patch adds these parameters to `joint_trajectory_controller`. Without them it works as before.

| Parameter | Meaning |
| --- | --- |
| `spline_channel` | spline channel, 0 by default |
| `sync_ready_bit`, `sync_partner_bit` | `[byte, bit]` in the user memory (M) for this controller and for its partner. `bit + 4` is used too, so `bit` is 0 to 3 |
| `sync_partner_axes` | axes that stop together with the own axes |
| `sync_timeout` | seconds to wait for the partner, 2.0 by default |

A controller with a goal waits until its partner has a goal too. Then both splines are armed with the same trigger, "my bit AND the bit of the partner", and start in the same cycle. If the partner gets no goal, nothing moves and the goal is aborted. A goal counts for one start only, so a controller that finishes first cannot start again alone while its partner is still moving. If one goal is canceled, all axes stop and the goal of the partner is aborted.

**Do not call `Stop` on a spline that waits for its trigger.** With WMX3 3.7.0.0 on Linux it blocked the engine, and every call after it timed out. The patch lets the spline start and stops it after 5 ms.

### The arm and the table

Start the launch file in one terminal, the recorder in another one, and the drawing in a third one. The last number of the recorder is the seconds without motion after which it ends. The drawing starts three seconds after the arm reached its first point, so use 5:

```bash
source env.sh ~/ws-sync
python3 sync/make_config.py table config
ros2 launch sync/sync.launch.py kind:=table
```

```bash
source env.sh ~/ws-sync
ros2 run wmx_r2_observe record_axes shapes.csv 8 5
```

```bash
source env.sh ~/ws-sync
python3 sync/draw_shapes.py
```

The table and the tip of the arm follow the same star, diamond, and circle. `shapes_to_rrd.py` prints how far the tip was from the mark on the table:

```bash
/opt/rerun-venv/bin/python sync/shapes_to_rrd.py shapes.csv
```

For two trajectories, use `table-split` and `draw_shapes.py split`, and record `split.csv`. With both files, `shapes_to_rrd.py` makes the recording:

```bash
/opt/rerun-venv/bin/python sync/shapes_to_rrd.py shapes.csv split.csv movensys-manipulator shapes.rrd
```

`draw_flower.py` is used in the same way. The arm draws small circles while the table moves on a large one, and together they draw a flower. `table_to_rrd.py` prints how far the pen was from the line, and makes the recording:

```bash
/opt/rerun-venv/bin/python sync/table_to_rrd.py flower.csv
/opt/rerun-venv/bin/python sync/table_to_rrd.py flower.csv movensys-manipulator table.rrd
```

`spline_start` draws the flower, or the shapes with a file from `shapes.py`, with the WMX3 API alone (`kind:=table`), to compare ways to start and stop. The modes are described at the top of `spline_start.cpp`:

```bash
python3 sync/flower.py flower-points.csv
ros2 run wmx_r2_observe spline_start flower-points.csv trigger all
```

Restart the launch file after the mode `waiting`.

### Two arms

```bash
source env.sh ~/ws-sync
python3 sync/make_config.py twin config
ros2 launch sync/sync.launch.py kind:=twin
```

```bash
source env.sh ~/ws-sync
ros2 run wmx_r2_observe record_axes together.csv 12 5
```

```bash
source env.sh ~/ws-sync
python3 sync/draw_mirror.py
```

Record `free.csv` with `twin-free` in the same way. Then:

```bash
/opt/rerun-venv/bin/python sync/mirror_to_rrd.py together.csv free.csv
/opt/rerun-venv/bin/python sync/mirror_to_rrd.py together.csv free.csv movensys-manipulator mirror.rrd
```

`draw_mirror.py cancel 3.5` cancels the goal of the left arm on the way, `left` sends only one trajectory, and `refused` sends the right arm a trajectory that WMX3 refuses.

## A tool along the normal of a sphere

`arm/trace_sphere.py` traces a spiral on a sphere at constant speed. The arguments are the direction of the tool (`normal`: perpendicular to the surface, `down`: always vertical), the points per second, and the speed in mm/s. The sphere, the tool and the spiral are in `arm/sphere.py`. **Simulation only: there is no force sensor, and nothing checks for collisions.** Start `./launch.sh arm`, and `record_cycles` in another terminal before each run:

```bash
ros2 run wmx_r2_observe record_cycles normal.csv    # then: python3 arm/trace_sphere.py normal 10 40
ros2 run wmx_r2_observe record_cycles down.csv      # then: python3 arm/trace_sphere.py down 10 40
ros2 run wmx_r2_observe record_cycles few.csv       # then: python3 arm/trace_sphere.py normal 1 40
/opt/rerun-venv/bin/python arm/sphere_to_rrd.py down.csv normal.csv few.csv movensys-manipulator sphere.rrd
```

With 10 points per second, the commands stay within 0.001 mm of the sphere and 0.001 degrees of its normal, at 39.99 to 40.01 mm/s. With 1 point per second, the tool is up to 6.4 mm inside the sphere. `sphere_to_rrd.py <CSV file>` prints these values, and `sphere_to_csv.py` writes them every 5 ms.

If `record_cycles` is stopped by force, the log channel stays open and the next run fails with error 69657. Restart `launch.sh`.

## On a busy computer

`arm/busy_sphere.py` traces the same spiral at 40 mm/s while other programs only calculate. `trajectory` sends the whole path once to `joint_trajectory_controller`; `stream` sends one target every 10 ms to `joint_position_controller`, 50 ms ahead by default. The second argument is the number of busy programs. They run only during the tracing, and the computer responds slowly then. **Simulation only.** Start `./launch.sh arm`, and `record_cycles` in another terminal before each run:

```bash
ros2 run wmx_r2_observe record_cycles stream.csv    # then: python3 arm/busy_sphere.py stream 64
ros2 run wmx_r2_observe record_cycles once.csv      # then: python3 arm/busy_sphere.py trajectory 64
ros2 run wmx_r2_observe record_cycles quiet.csv     # then: python3 arm/busy_sphere.py stream 0
/opt/rerun-venv/bin/python arm/busy_to_rrd.py stream.csv once.csv quiet.csv movensys-manipulator busy.rrd
```

On 4 cores with 64 busy programs, the speed stays at 40.0 mm/s when the trajectory is sent once, and varies from 0 to 117 mm/s when the targets are sent one by one (three runs each). `busy_to_rrd.py <CSV file>` prints these values.

## An output at chosen places

`arm/path_output.cpp` is a node that runs next to WMX R2 and switches output 1.0 at given times of the next trajectory, with events in the WMX3 engine. WMX R2 itself is unchanged. The action `/path_output/follow_joint_trajectory` has the type `control_msgs/action/FollowJointTrajectory`: the goal has one joint, `output`, and each point has a time and 1 (on) or 0 (off). The last point must be 0, because all remaining events fire when the arm is stopped on the way. Send this goal while the arm stands still, and the trajectory of the arm after it is accepted. The goal ends when the arm stops. Every trajectory after that needs a new goal.

`arm/dispense_sphere.py` traces the spiral and switches every 60 degrees around the sphere (`arm/dispense_plan.py`), 18 times. `engine` uses the node; `clock` and `feedback` call the service `/wmx/io/set_out_bit` of WMX R2 during the motion, by the time since the start or by the position in `/joint_states`. The second argument is the number of busy programs. **Simulation only.** Build, start `./launch.sh arm` and the node, and start `record_cycles` in another terminal before each run. The 4 is the number of seconds without motion that ends the recording:

```bash
ros2 run wmx_r2_observe path_output
ros2 run wmx_r2_observe record_cycles engine.csv 4    # then: python3 arm/dispense_sphere.py engine 64
ros2 run wmx_r2_observe record_cycles clock.csv 4     # then: python3 arm/dispense_sphere.py clock 64
/opt/rerun-venv/bin/python arm/dispense_to_rrd.py clock.csv engine.csv movensys-manipulator dispense.rrd
```

On 4 cores with 64 busy programs, all switches come within 0.08 mm of their places with `engine`, up to 9.4 mm late with `clock`, and up to 28.7 mm late with `feedback` (three runs each; the two callers are Python programs with ordinary priority). `dispense_to_rrd.py <CSV file>` prints these values. With `--csv <new CSV file>` before the files, it also writes a table.

## A new destination without a stop

`arm/seamless_trajectory.cpp` is a node that runs next to WMX R2 and takes a new trajectory while the arm is moving. WMX R2 itself is unchanged. The action `/seamless/follow_joint_trajectory` has the type `control_msgs/action/FollowJointTrajectory`. The motion continues from the present position, velocity and acceleration, so do not send a start point; give velocities and accelerations for the points on the way (0 when left out). Goals above 3 rad/s or 10 rad/s^2 are rejected, and the old motion goes on. A replaced goal ends as aborted, with the text "Replaced by a newer goal". Do not use the trajectory action of WMX R2 at the same time.

The node sends a position for every 1 ms through the `CyclicBuffer` of WMX3 and keeps 50 ms in it (`-p lead_ms:=50`). `-p priority:=20` refills it from a real-time thread; the default is an ordinary one. The buffer stays open: with a `CloseCyclicBuffer` after every goal, the engine API stopped answering (error 270) after 2 to 30 short goals.

`arm/redirect_arm.py` moves from A to B and changes the destination to C after 1.2 s. `seamless` uses the node, `cancel` cancels the goal of WMX R2 and sends the new one after the stop, and `overwrite` shows that WMX R2 refuses a goal during a motion (error 1554). The second argument is the number of busy programs. **Simulation only: nothing checks for collisions.** Build, start `./launch.sh arm` and the node, and start `record_cycles` in another terminal before each run:

```bash
ros2 run wmx_r2_observe seamless_trajectory
ros2 run wmx_r2_observe record_cycles seamless.csv 4    # then: python3 arm/redirect_arm.py seamless
ros2 run wmx_r2_observe record_cycles cancel.csv 4      # then: python3 arm/redirect_arm.py cancel
/opt/rerun-venv/bin/python arm/redirect_to_rrd.py cancel.csv seamless.csv movensys-manipulator redirect.rrd
```

From A to C takes 3.0 s with `seamless` and 3.9 s with `cancel` (three runs each, no busy programs). `redirect_to_rrd.py <CSV file>` prints these values.

## A path that is corrected with a distance sensor

`seamless_trajectory` also takes the values of a distance sensor. Publish the gap between the tool and the surface to `/seamless/gap` (`std_msgs/msg/Float64`, in meters, above 0 when the tool is too far). While a goal is running, `/seamless/correct` (`std_srvs/srv/SetBool`) with `true` moves the arm along the tool, on top of the trajectory, until the gap is 0; `false` takes it back. The correction stays within 3 mm. `-p smoothing_ms:=10` makes it calmer (more) or faster (less).

`arm/distance_sensor.cpp` stands in for the sensor. It calculates the gap from the command positions, to a sphere that is 1 mm further along x than `sphere.py` says (`-p offset_mm:="[1.0, 0.0, 0.0]"`). `-p noise_mm:=0.05` adds noise, and `-p delay_ms:=20` makes the values late.

**Simulation only. Nothing stops the arm when the sensor stops:** the last correction stays, and the goal still ends as a success. Nothing checks for collisions either.

This needs Eigen (`apt install libeigen3-dev`). Build, start `./launch.sh arm`, the node and the sensor, and start `record_cycles` in another terminal before each run:

```bash
ros2 run wmx_r2_observe seamless_trajectory --ros-args -p lead_ms:=5    # As in the article. Prefer 50 for other uses: see the next section.
ros2 run wmx_r2_observe distance_sensor
ros2 run wmx_r2_observe record_cycles plain.csv 4      # then: python3 arm/follow_sphere.py plain
ros2 run wmx_r2_observe record_cycles correct.csv 4    # then: python3 arm/follow_sphere.py correct
/opt/rerun-venv/bin/python arm/follow_to_rrd.py plain.csv correct.csv movensys-manipulator follow.rrd
```

The largest error is 0.66 mm without the sensor and 0.012 mm with it, or 0.035 mm with `lead_ms` 50 (three runs each). `follow_to_rrd.py <CSV file>` prints these values.

## A sphere with bumps, and a sensor that looks ahead

`arm/bumps.py` describes the sphere with smooth bumps, 1.5 mm high and 30 mm apart. `distance_sensor` has the same shape with `-p bump_mm:=1.5`. A correction is always a little late, so on bumps it leaves an error. With `-p ahead_mm:=3.0` the sensor measures 3 mm in front of the tool, in the direction of travel, and publishes the measured points to `/seamless/surface` (`geometry_msgs/msg/Point`, in meters, in the frame of the base) instead of the gap. `seamless_trajectory` finds out when the tool gets to each point and corrects the path at that time. It needs the length of the tool for this (`-p tool_mm:=50.0`). The first 3 mm are not measured.

`arm/bumpy_sphere.py` has four modes. `plain` sends the path of the sphere without bumps, and `sensor` lets the node correct it. `known` puts the bumps into the path, and `normal` also turns the tool with them. **Simulation only: the sensor is a calculation, and nothing checks for collisions.** Start `./launch.sh arm`, the node and the sensor, and start `record_cycles` in another terminal before each run:

```bash
ros2 run wmx_r2_observe seamless_trajectory --ros-args -p lead_ms:=50
ros2 run wmx_r2_observe distance_sensor --ros-args -p offset_mm:="[0.0, 0.0, 0.0]" -p bump_mm:=1.5 -p ahead_mm:=3.0
ros2 run wmx_r2_observe record_cycles ahead.csv 4    # then: python3 arm/bumpy_sphere.py sensor
```

Start the sensor again without `ahead_mm` for `below.csv`. The recording in the article was made with `lead_ms:=5` for both files. Use 5 only in Simulation and only to get the same waveforms, because the arm can stop abruptly. `bumpy_sphere.py normal 15` runs at 15 mm/s, because the joints would need too much acceleration at 40 mm/s.

```bash
/opt/rerun-venv/bin/python arm/bumpy_to_rrd.py below.csv ahead.csv movensys-manipulator bumpy.rrd
python3 arm/bumpy_to_rrd.py 40 ahead.csv    # Prints the largest errors. 40 is the speed in mm/s.
```

| Sensor | `lead_ms` | Largest error |
| --- | ---: | ---: |
| not used (`plain`) | 5 or 50 | 1.50 mm |
| at the tool | 5 / 50 | 0.29 / 0.82 mm |
| 3 mm ahead | 5 or 50 | 0.048 mm |
| 5 mm ahead | 5 or 50 | 0.12 mm |

Three runs each. **Prefer `lead_ms` 50.** With 5, the buffer ran empty in 3 of 38 runs, and the arm stopped for 1 to 3 ms without decelerating.

## Around a box with MoveIt 2

`arm/avoid_box.py` puts a box between A and B. The arm first repeats the straight line, which goes through the box, and then returns around it on a trajectory from MoveIt 2. **Simulation only.**

Install MoveIt 2 (we used 2.12.4) and build the model of the arm:

```bash
sudo apt install ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners-ompl ros-jazzy-moveit-kinematics ros-jazzy-moveit-simple-controller-manager ros-jazzy-xacro
git clone https://github.com/movensys/movensys-manipulator
ln -s "$PWD/movensys-manipulator/movensys_manipulator_description" ~/ws/src/
cd ~/ws && colcon build --packages-select movensys_manipulator_description
```

Start `./launch.sh arm`, then each of these in its own terminal after `source env.sh`:

```bash
ros2 launch arm/moveit/moveit.launch.py
python3 arm/record_joints.py box.csv
python3 arm/avoid_box.py 0.03 0.3
```

The arguments of `avoid_box.py` are the margin around the box in meters, the seconds to average (0: MoveIt 2 sends its trajectory by itself), and a number of round trips. `python3 arm/avoid_box.py 0 0 5` goes around the box ten times without the straight line.

`box_to_rrd.py` prints the smallest distance to the box in every move, and makes a Rerun recording if you name an RRD file:

```bash
/opt/rerun-venv/bin/python arm/box_to_rrd.py box.csv movensys-manipulator box.rrd
```

`arm/moveit/` describes the arm without the table and the gripper of the original model, and checks all pairs of links except neighbors. The path is different in every run. In ten moves each, the smallest distance was 1 to 36 mm with the exact box, 41 to 60 mm with a margin of 30 mm, and at least 32 mm with the margin and averaging.

## A box that appears during the move

`arm/sudden_box.py` lets MoveIt 2 plan from A to B without a box, and adds the box after the arm has started. It writes the joint angles to a CSV file by itself. **Simulation only: the arm can go through the box.** Start `./launch.sh arm` and `arm/moveit/moveit.launch.py` as above, then:

```bash
python3 arm/sudden_box.py fast.csv 0.5 1 0.03 1.0
python3 arm/sudden_box.py slow.csv 0.57 2 0.03 0.3
/opt/rerun-venv/bin/python arm/sudden_to_rrd.py fast.csv "1.0 rad/s" slow.csv "0.3 rad/s" movensys-manipulator sudden.rrd
```

The arguments are the seconds from the start of the motion to the box, how to plan again (0: only stop, 1: leave it to MoveIt 2, 2: also make the margin smaller), the margin in meters, and the speed limit in rad/s.

MoveIt 2 cancels the trajectory and WMX R2 calls `Stop`, which brakes at about the maximum acceleration of the trajectory. With the box at about 23 mm, the first command stops 12 to 14 mm inside it, and the second stops 8 mm before it and then goes around.

## Around that box without a stop

With a time in `header.stamp`, `seamless_trajectory` keeps the arm on the old goal until then and begins the new one at that time. `arm/dodge_box.py` uses this to plan while the arm is moving:

1. Take the position and speed that the arm will have after the budget (0.3 s), and send a trajectory that brakes from there. The arm now stops even if the rest takes too long.
2. Ask MoveIt 2 for trajectories from that place, as many as fit in the time. MoveIt 2 plans from rest, so the program leaves out the beginning of each plan and joins the rest to the moving arm.
3. Ask MoveIt 2 whether the joining piece is free of the box, and send the trajectory for the same time. It takes the place of the one before. A shorter plan replaces it again.

If the arm could not brake any more after the budget, it brakes at once. The same happens in `moving_box.py` and `reflex_box.py` if the node rejects the trajectory that brakes; after three more rejections they cancel the goal, and the node brakes by itself. After a stop, the program plans from there. **Simulation only: the arm can go through the box.** Build, start `./launch.sh arm`, `arm/moveit/moveit.launch.py` and the node, and start `record_cycles` in another terminal before each run:

```bash
ros2 run wmx_r2_observe seamless_trajectory
ros2 run wmx_r2_observe record_cycles stop.csv 3    # then: python3 arm/dodge_box.py 0.8 stop
ros2 run wmx_r2_observe record_cycles flow.csv 3    # then: python3 arm/dodge_box.py 0.8 flow
/opt/rerun-venv/bin/python arm/dodge_to_rrd.py movensys-manipulator 0.8 stop.csv flow.csv dodge.rrd
```

The arguments of `dodge_box.py` are the seconds from the start of the motion to the box, `flow` or `stop`, the budget in seconds, and the number of busy programs. `dodge_to_rrd.py movensys-manipulator 0.8 <CSV file>` prints the values of a run.

In ten runs each, `flow` never stopped and took 3.1 to 6.3 s from the box to the goal (median 4.5 s), and `stop` took 4.8 to 5.4 s (median 4.9 s). With a box after 1.1 s, or with 64 busy programs, `flow` always stopped first. The arm did not touch the box in any of these runs.

## A box that moves

`arm/moving_box.py` does the same with a box that moves toward the arm, and it keeps looking at the box. When the rest of the trajectory does not keep clear of the box, it plans again in the way described above. There are three ways to look at the box:

- `once`: where the box was when it appeared.
- `again`: where the box is now.
- `ahead`: where the box will be at each moment. The program knows its speed. MoveIt 2 only plans around boxes that stand still, so it gets one large box around all places of the next second.

Start the same programs as above, and `record_cycles` before each run. `6` is more than the arm stands still in most runs.

```bash
ros2 run wmx_r2_observe record_cycles again.csv 6    # then: python3 arm/moving_box.py 0.1 again
ros2 run wmx_r2_observe record_cycles ahead.csv 6    # then: python3 arm/moving_box.py 0.1 ahead
/opt/rerun-venv/bin/python arm/moving_to_rrd.py movensys-manipulator 0.1 again.csv ahead.csv moving.rrd
```

The arguments of `moving_box.py` are the speed of the box in m/s, `once`, `again` or `ahead`, the seconds from the start of the motion to the box (0.8), and the budget in seconds (0.3). `moving_to_rrd.py movensys-manipulator 0.1 <CSV file>` prints the values of a run. **Simulation only: the arm can go through the box.**

In how many of ten runs the arm touched the box, which appeared 0.8 s after the start:

| Speed of the box | `once` | `again` | `ahead` |
| ---: | ---: | ---: | ---: |
| 50 mm/s | 0 | 0 | 0 |
| 100 mm/s | 7 | 7 | 0 |
| 200 mm/s | 8 | 10 | 0 |
| 400 mm/s | 5 | 0 | 0 |
| 800 mm/s | 0 | 0 | 0 |

With `again`, the box comes closer while the program plans, and hits the arm while it brakes or just after it stopped. At 400 mm/s it passed 3 to 5 mm away. At 800 mm/s it is gone before the arm gets there.

## Slow down first, and keep looking

`arm/reflex_box.py` takes two ideas from how a person reacts to a box. `brake` slows down at once and goes over to the first plan, and `search` keeps asking MoveIt 2 for plans on the way and takes every one that arrives at least 0.1 s earlier. Start the same programs as for `dodge_box.py`, and `record_cycles` before each run:

```bash
ros2 run wmx_r2_observe record_cycles reflex.csv 4    # then: python3 arm/reflex_box.py 2 brake search
```

The first argument makes the same motion 1, 1.5 or 2 times as fast, with the square of that in acceleration. `blind`, `wait` or `brake` is what the arm does when the box appears, and `stay` or `search` what it does afterwards. **Simulation only: the arm can go through the box.**

`arm/reflex_to_rrd.py` prints the values of a run, or makes a recording of five runs at the same pace (`blind stay`, `wait stay`, `brake stay`, `wait search` and `brake search`, in this order):

```bash
/opt/rerun-venv/bin/python arm/reflex_to_rrd.py movensys-manipulator 2 reflex.csv
/opt/rerun-venv/bin/python arm/reflex_to_rrd.py movensys-manipulator 2 wait.csv check.csv brake.csv check-search.csv brake-search.csv reflex.rrd
```

Seconds from the box to the goal in ten runs each (shortest, median, longest):

| Pace | `blind stay` | `wait stay` | `brake stay` | `wait search` | `brake search` |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 2.7, 3.8, 6.8 | 2.9, 4.1, 5.3 | 3.0, 4.6, 6.0 | 2.6, 3.1, 3.5 | 2.7, 3.1, 3.7 |
| 1.5 | 2.0, 3.1, 5.0 | 2.5, 3.1, 4.7 | 2.0, 3.2, 4.3 | 1.8, 2.2, 2.8 | 1.8, 2.0, 2.4 |
| 2 | stuck in 26 of 30 | 2.0, 2.6, 3.3 | 1.6, 2.2, 2.4 | 1.5, 1.7, 1.9 | 1.4, 1.6, 2.8 |

At a pace of 2, `blind` was measured 30 times. In 26 runs it stopped 1 mm from the box. MoveIt 2 saw this as touching, and found no way out. The other 4 runs found a plan before the stop and took 2.0 to 2.5 s, but 3 of them came within about 1 mm of the box. `wait` noticed each time that 0.3 s would be too long, and braked at once. In the other 140 runs, the arm stayed at least 30 mm away.

The medians at a pace of 2. The spare time is how long it would take to touch the box at the present closing speed, at its shortest in each run:

| | Time [s] | Nearest [mm] | Spare time [s] | Mean speed of the tip [m/s] |
| --- | ---: | ---: | ---: | ---: |
| `blind stay` | stuck in 26 of 30 | 1 | 0.04 | 0.59 until the stop |
| `wait stay` | 2.6 | 49 | 0.20 | 0.46 |
| `brake stay` | 2.2 | 48 | 0.16 | 0.58 |
| `wait search` | 1.7 | 45 | 0.15 | 0.60 |
| `brake search` | 1.6 | 50 | 0.16 | 0.68 |

## Between two boxes

`arm/two_boxes.py` hangs a second box above the first. The arguments are the space between them in meters, whether to stop at a waypoint between them (1 or 0), and the number of round trips (0: only from A to B). **Simulation only.** Start `./launch.sh arm` and `arm/moveit/moveit.launch.py` as above. Record each run with `python3 arm/record_joints.py free.csv` (then `way.csv`) in another terminal:

```bash
python3 arm/two_boxes.py 0.25 0
python3 arm/two_boxes.py 0.25 1
/opt/rerun-venv/bin/python arm/two_boxes_to_rrd.py 0.25 free.csv "A to B" way.csv "A to B, through the space" movensys-manipulator two.rrd
```

`python3 arm/plan_two_boxes.py plans.csv` only asks for 40 plans at each of six spaces, without moving the arm. In three such runs (120 plans each), the hand went between the boxes 63 times at 40 cm, 8 times at 25 cm, and never at 20 cm; it usually goes around the near side. With the waypoint, the arm also goes through 16 cm.

MoveIt 2 keeps a box after the program ends, so the program removes the upper box at the end. If you stop it by force, restart `moveit.launch.py`.

## A plate that stays level

`arm/level_plate.py` attaches a plate to the hand and lets MoveIt 2 carry it around the box. The plate stays level because of an orientation constraint on the path (`path_constraints`). **Simulation only: nothing holds the plate.** Start `./launch.sh arm` and `arm/moveit/moveit.launch.py` as above, then, each in its own terminal:

```bash
ros2 run wmx_r2_observe record_cycles level.csv 8
python3 arm/level_plate.py 5 4
```

The arguments are the largest tilt in degrees (0: no condition), the number of searches that MoveIt 2 runs at the same time (by default it also joins parts of the paths they find), and a number of tests. With a number of tests, the arm only goes to the start, and the program prints statistics of the plans.

```bash
/opt/rerun-venv/bin/python arm/level_to_rrd.py movensys-manipulator level.csv                    # prints the values
/opt/rerun-venv/bin/python arm/level_to_rrd.py movensys-manipulator none.csv level.csv level.rrd # no condition, and level
```

| Tilt, searches at once | Plans found | Planning [s] | Motion [s] | Largest tilt [deg] |
| --- | ---: | ---: | ---: | ---: |
| no condition, 1 | 73 of 100 | 0.05 | 5.1 | 14 to 110 |
| 5, 1 | 30 of 30 | 1.2 | 8.2 | 0.4 to 4.5 |
| 5, 4 | 30 of 30 | 2.6 | 6.0 | 0.4 to 4.5 |
| 10, 4 | 30 of 30 | 1.3 | 5.5 | 2.4 to 8.6 |
| 2, 4 | 30 of 30 | 5.1 | 6.6 | 0.1 to 1.9 |

The times are medians. MoveIt 2 checks the tolerance on each of two axes, so the program divides the tilt by the square root of 2. Without that, 17 of 30 plans for 5 degrees tilted more, up to 6.4 degrees. In ten runs on WMX3, the plate tilted 2.7 to 4.5 degrees. With the acceleration at the center of its upper side included, it was 5.0 to 8.1 degrees, and up to 9.2 degrees at the corners. These values use every cycle (1 ms); the CSV files of `--csv` hold every tenth one.

### Without corners

The plan of MoveIt 2 has one or two corners, where the arm almost stops. `arm/level_smooth.py` rounds them off. It averages the path of MoveIt 2 as positions and headings of the hand, which keeps the plate level, and chooses new times within 1 rad/s and 1 rad/s^2. Then it calculates the trajectory that WMX3 makes of these points, a cubic spline that starts and ends at rest, and lets MoveIt 2 check it for collisions every 10 ms. It takes the arguments of `level_plate.py`:

```bash
ros2 run wmx_r2_observe record_cycles round.csv 25
python3 arm/level_smooth.py 5 4
```

With a CSV file from `level_to_rrd.py --csv`, it rounds off the path in that file. `--speed` makes a recording with the speed of the hand:

```bash
/opt/rerun-venv/bin/python arm/level_to_rrd.py movensys-manipulator level.csv round.csv --speed round.rrd
```

Of 30 plans, 27 could be rounded off, and 24 of them became shorter. The change of the motion time was between -20 % and +6 %, with a median of -12 %. The calculation and the collision check took 2 s (median) and up to 6 s, so let the recorder wait long enough. In ten runs on WMX3, the plate tilted 0.01 degrees or less, and 3.0 to 4.2 degrees with the acceleration included. WMX3 connects the points with a spline, and the acceleration of a joint was up to 1.2 rad/s^2, as with the plans of MoveIt 2 (up to 1.3). A path that leads the hand close to the space above the base cannot be rounded off, because the hand cannot point straight down there. The program then asks for another plan.

## From the command line to a program

`move_axis.py` sends the same request as the `ros2 service call` above. Run it with `python3 move_axis.py` while `general` is running and the servo of axis 0 is on.

## Plots

```bash
/opt/rerun-venv/bin/python to_rrd.py r2-goal-stopped logs 1 r2-goal-stopped.rrd
```

The cases are `r2-about-ros2`, `r2-axes-service`, `r2-cmd-vel-stamp`, `r2-trajectory-first-point`, `r2-goal-stopped`, and `r2-servo-off-next-goal`. A command position that is not a number breaks the line in the plot; it is `nan` or `-nan` in the CSV.

## CSV columns

`axis0` and `axis1` are the wheels (`diff`), joint1 and joint2 (`arm`), or plain axes (`general`). `command`, `feedback`, and `velocity` are in the user unit of the parameter file: radians for the wheels and the arm. `event` marks the cycle that the program read just before it sent a command or just after it got an answer.

## The same servo-off problem without ROS

`servo_off_spline.cpp` uses only the WMX3 API. It switches the servos off one axis at a time during a spline, switches them on again, and starts another spline.

```bash
g++ -std=c++17 -Wno-deprecated-declarations -I/opt/wmx3/include servo_off_spline.cpp -o servo_off_spline \
  -L/opt/wmx3/lib -ladvancedmotionapi -lcoremotionapi -lwmx3api -limdll -pthread -ldl -lrt -Wl,-rpath,/opt/wmx3/lib
```

In three runs each, `each` left the next spline stuck at its first cycle with 3 and 6 axes, and `each` with 2 axes, `all` with 6 axes, and `stop-first` with 6 axes ran normally. In the ROS runs, and in an earlier version of this program, the command position became NaN instead of staying at the first cycle. We have not found what decides between the two. Either way the axes do not follow the spline.
