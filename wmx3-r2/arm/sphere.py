"""A spiral on a sphere at constant speed, with the tool along the normal of the surface."""
import numpy as np

from kinematics import flange, solve

CENTER, RADIUS = np.array([0.34, -0.05, 0.17]), 0.08  # The sphere [m], in the frame of the base of the arm.
TOOL = 0.05  # A thin straight tool on the flange [m]. It is not part of the model of the arm.
FIRST, LAST, PITCH = np.radians(12), np.radians(45), 0.015  # From the top [rad], and between two turns [m].
RAMP = 1.0  # Seconds to reach the constant speed, and to stop.


def ramp(t):
    """Distance / speed after t seconds of acceleration. The acceleration is 0 at both ends."""
    x = np.clip(t / RAMP, 0, 1)
    return RAMP * (x**3 - x**4 / 2) + np.maximum(t - RAMP, 0)


def spiral(speed, times=None):
    """Unit normals along the spiral at these seconds, and the seconds of the whole path."""
    tilt = np.linspace(FIRST, LAST, 20001)
    turn = np.pi / 2 + (tilt - FIRST) * RADIUS * 2 * np.pi / PITCH  # From the left side of the arm.
    normals = np.c_[np.sin(tilt) * np.cos(turn), np.sin(tilt) * np.sin(turn), np.cos(tilt)]
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(normals, axis=0), axis=1))] * RADIUS
    total = length[-1] / speed + RAMP
    if times is None:
        return None, total
    t = np.asarray(times)
    done = np.where(t < total / 2, ramp(t), length[-1] / speed - ramp(total - t)) * speed
    found = np.array([np.interp(done, length, normals[:, i]) for i in range(3)]).T
    return found / np.linalg.norm(found, axis=1, keepdims=True), total


def lean(normal, down):
    """Turn the tool from straight down to against the normal, by the shortest way."""
    axis = np.cross([0, 0, 1], normal)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return (np.eye(3) + cross + cross @ cross / (1 + normal[2])) @ down


def touch(normal, orientation, seed):
    """Joint angles that put the end of the tool on the sphere."""
    return solve(CENTER + RADIUS * normal - TOOL * orientation[:, 2], orientation, seed)


def tool(angles):
    """End of the tool [m] and its direction."""
    position, orientation, _ = flange(angles)
    return position + TOOL * orientation[:, 2], orientation[:, 2]
