"""Forward and inverse kinematics of the Dobot CR3A, just enough to move the flange in a straight line."""
import numpy as np

# Origin of each joint in the frame of the previous one: xyz [m] and rpy [rad].
# From dobot_cr3a.xacro in https://github.com/movensys/movensys-manipulator (MIT License).
JOINTS = [
    ((0, 0, 0.1283), (0, 0, 0)),
    ((0, 0, 0), (1.5708, 1.5708, 0)),
    ((-0.274, 0, 0), (0, 0, 0)),
    ((-0.23, 0, 0.1283), (0, 0, -1.5708)),
    ((0, -0.116, 0), (1.5708, 0, 0)),
    ((0, 0.105, 0), (-1.5708, 0, 0)),
]
LOWER = np.array([-3.0, -1.57, -2.55, -2.5, -0.1, -3.0])
UPPER = np.array([3.0, 1.1, 0.2, 2.5, 3.0, 3.0])


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) \
        @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def flange(angles):
    """Position and orientation of the flange for six joint angles, and the Jacobian."""
    position, orientation, origins, axes = np.zeros(3), np.eye(3), [], []
    for (xyz, rpy), angle in zip(JOINTS, angles):
        position = position + orientation @ np.array(xyz)
        orientation = orientation @ rotation(*rpy)
        origins.append(position)
        axes.append(orientation[:, 2])
        orientation = orientation @ rotation(0, 0, angle)
    jacobian = np.vstack([np.array([np.cross(a, position - o) for a, o in zip(axes, origins)]).T, np.array(axes).T])
    return position, orientation, jacobian


def solve(target, orientation, seed):
    """Joint angles that put the flange at a position and orientation, starting the search from seed."""
    angles = np.array(seed, dtype=float)
    for _ in range(200):
        position, current, jacobian = flange(angles)
        turn = sum(np.cross(current[:, i], orientation[:, i]) for i in range(3)) / 2
        error = np.concatenate([target - position, turn])
        if np.abs(error).max() < 1e-7:
            if (angles < LOWER).any() or (angles > UPPER).any():
                raise ValueError(f"Outside the joint range: {angles}")
            return angles
        angles += jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
    raise ValueError(f"Cannot reach {target}")
