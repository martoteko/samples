"""Says before the move whether the arm can follow a line, and compares the answer with the recorded moves.

Usage: python3 check_line.py <robot parameter file> [<CSV file of robot.cpp>...]
Without a CSV file, it looks for the highest speed from 50 to 400 mm/s at which each line passes.
It follows the line in steps of 1 ms, as the engine does, and takes the limits of the joints from the parameter file.
"""
import csv
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "wmx3-r2" / "arm"))
from kinematics import flange  # noqa: E402

LINES = {  # Joint angles at the start [deg], and the distance in Y [mm]. The same as in robot.cpp.
    "out": ((55.1999, -10.8474, -89.7764, 10.6241, 90.0005, 55.1999), 650),
    "near": ((92.5629, 10.7951, -98.9142, -1.8802, 90.0006, 92.5629), -600),
    "base": ((87.7849, 8.5512, -97.1196, -1.4310, 90.0006, 87.7849), -600),
    "wrist": ((-14.9180, -29.6359, -87.1520, 88.1574, 16.8848, -152.4181), 360),
}


def limits(path):
    """Lower and upper angle, speed and acceleration of the six joints [rad]. The file has them in radians."""
    def values(name):
        return np.array([float(e.text) for e in ET.parse(path).iter(name)][:6])
    return values("MinAngle"), values("MaxAngle"), values("VelocityLimit"), values("AccelerationLimit")


def follow(position, orientation, angles):
    """The joint angles for the next pose, very close to the present one."""
    for _ in range(30):
        tip, turn, jacobian = flange(angles)
        error = np.concatenate([position - tip, sum(np.cross(turn[:, i], orientation[:, i]) for i in range(3)) / 2])
        if np.abs(error).max() < 1e-9:
            return angles
        angles = angles + np.linalg.solve(jacobian.T @ jacobian + 1e-12 * np.eye(6), jacobian.T @ error)
    return None


def predict(start, distance, speed, limit):
    """What stops the line, on which joint, and after how many mm. The speed rises and falls in one second."""
    lower, upper, fastest, strongest = limit
    length = abs(distance)
    rise = min(1.0, (length / speed) ** 0.5)  # A short line starts to slow down before it reaches the speed.
    top, seconds = speed * rise, length / (speed * rise) + rise
    t = np.arange(1, int(seconds * 1000) + 1) / 1000
    way = np.where(t < rise, speed * t**2 / 2,
                   np.where(t < seconds - rise, top * (t - rise / 2), length - speed * (seconds - t)**2 / 2))
    angles = np.radians(start)
    velocity = np.zeros(6)
    origin, orientation, _ = flange(angles)
    done = 0.0
    for s in way:
        following = follow(origin + [0, np.sign(distance) * s / 1000, 0], orientation, angles)
        if following is None:
            return "no angles", None, done
        new_velocity = (following - angles) * 1000
        for name, over in (("range", np.maximum(lower - following, following - upper)),
                           ("acceleration", np.abs(new_velocity - velocity) * 1000 - strongest),
                           ("speed", np.abs(new_velocity) - fastest)):
            if over.max() > 0:
                return name, int(over.argmax()) + 1, done
        angles, velocity, done = following, new_velocity, s
    return "passes", None, length


def recorded(path):
    """Distance that the flange went [mm], and its speed before and after the last moving cycle [mm/s]."""
    with Path(path).open(newline="") as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    tips = np.array([flange(a)[0] for a in np.radians(rows[:, 1:7])]) * 1000
    speed = np.linalg.norm(np.diff(tips, axis=0), axis=1) * 1000
    velocity = np.abs(np.diff(rows[:, 1:7], axis=0)).max(axis=0) * 1000
    last = np.flatnonzero(speed > 1e-3)[-1]
    return np.linalg.norm(tips[-1] - tips[0]), speed[last], speed.max(), velocity


if __name__ == "__main__":
    limit = limits(sys.argv[1])
    for name in sys.argv[2:]:
        line, speed = Path(name).stem.split("-")[:2]
        why, joint, way = predict(*LINES[line], float(speed), limit)
        gone, final, highest, joints = recorded(name)
        print(f"{Path(name).stem}: predicted {why}{f' of joint {joint}' if joint else ''} at {way:.1f} mm, recorded {gone:.1f} mm, "
              f"last speed {final:.1f} mm/s, highest {highest:.1f} mm/s, fastest joint J{joints.argmax() + 1} {joints.max():.0f} deg/s")
    if len(sys.argv) == 2:
        for line, (start, distance) in LINES.items():
            slow, fast = 50, 401  # [mm/s]
            if predict(start, distance, slow, limit)[0] != "passes":
                print(f"{line}: does not pass at {slow} mm/s")
                continue
            while fast - slow > 1:
                middle = (slow + fast) // 2
                slow, fast = (middle, fast) if predict(start, distance, middle, limit)[0] == "passes" else (slow, middle)
            print(f"{line}: passes up to {slow} mm/s")
