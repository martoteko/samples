"""Trace the spiral of trace_sphere.py on a sphere with smooth bumps.

Usage: python3 bumpy_sphere.py [plain | known | normal | sensor] [speed in mm/s] [busy programs]
The defaults are sensor, 40 and 0.

"plain" sends the path on the sphere without bumps. "sensor" sends the same path and lets seamless_trajectory correct it.
"known" sends a path that includes the bumps. "normal" also turns the tool with the bumps, so that it stays perpendicular to them.

Start "./launch.sh arm" and seamless_trajectory first, and distance_sensor with -p offset_mm:="[0.0, 0.0, 0.0]" -p bump_mm:=1.5,
and with -p ahead_mm:=3.0 to look ahead. Simulation only: the sensor is not a real one, and nothing here checks for collisions.
"""
import sys

import numpy as np

from bumps import gap, surface
from follow_sphere import EVERY, LIFT, MOVE, STEP, WAIT, derive, run
from kinematics import flange, solve
from move_arm import READY, smooth
from sphere import CENTER, FIRST, PITCH, RADIUS, RAMP, TOOL, lean, ramp


LAST = np.radians(35)  # The spiral ends here, because a tool that leans with the bumps does not reach further.


def path(mode, speed):
    """Seconds, joint angles, velocities and accelerations: down, wait, spiral, wait, up."""
    tilt = np.linspace(FIRST, LAST, 20001)
    turn = np.pi / 2 + (tilt - FIRST) * RADIUS * 2 * np.pi / PITCH
    normals = np.c_[np.sin(tilt) * np.cos(turn), np.sin(tilt) * np.sin(turn), np.cos(tilt)]
    places = surface(normals) if mode in ('known', 'normal') else CENTER + RADIUS * normals
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(places, axis=0), axis=1))]
    total, before = length[-1] / speed + RAMP, MOVE + WAIT
    times = np.arange(0, np.ceil((total + 2 * before) / STEP / EVERY) * EVERY + 1) * STEP
    t = np.clip(times - before, 0, total)
    done = np.where(t < total / 2, ramp(t), length[-1] / speed - ramp(total - t)) * speed
    normals = np.array([np.interp(done, length, normals[:, i]) for i in range(3)]).T
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    places = surface(normals) if mode in ('known', 'normal') else CENTER + RADIUS * normals
    directions = gap(places)[1] if mode == 'normal' else normals
    down = flange(READY)[1]
    seed, angles = solve(CENTER + (RADIUS + TOOL) * np.array([0, 0, 1]), down, READY), []
    lifts = LIFT * (1 - smooth(np.clip(times / MOVE, 0, 1)) + smooth(np.clip((times - before - total - WAIT) / MOVE, 0, 1)))
    for place, direction, lift in zip(places, directions, lifts):
        orientation = lean(direction, down)
        seed = solve(place - (TOOL + lift) * orientation[:, 2], orientation, seed)
        angles.append(seed)
    return (*derive(times, angles), total)


if __name__ == '__main__':
    mode, speed, busy = sys.argv[1:] + ['sensor', '40', '0'][len(sys.argv) - 1:]
    if mode not in ('plain', 'known', 'normal', 'sensor'):
        raise SystemExit(__doc__)
    run(mode, *path(mode, float(speed) / 1000), mode == 'sensor', int(busy))
