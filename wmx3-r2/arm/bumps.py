"""The sphere of sphere.py with smooth bumps. distance_sensor.cpp has the same shape."""
import numpy as np

from sphere import CENTER, RADIUS

HEIGHT, WAVE = 0.0015, 0.030  # Of the bumps, and between two of them [m].


def height(normals):
    """How far the surface is above the sphere in these directions from the center [m]."""
    x, y = RADIUS * np.asarray(normals)[..., 0], RADIUS * np.asarray(normals)[..., 1]
    return HEIGHT * np.sin(2 * np.pi * x / WAVE) * np.sin(2 * np.pi * y / WAVE)


def surface(normals):
    """Points on the bumpy surface in these directions from the center."""
    return CENTER + (RADIUS + height(normals))[..., None] * normals


def gap(points):
    """Distance from the surface [m], below 0 inside, and the direction that is perpendicular to the surface."""
    def outside(p):
        away = np.linalg.norm(p - CENTER, axis=-1)
        return away - RADIUS - height((p - CENTER) / away[..., None])
    points, step = np.asarray(points), 1e-6
    slope = np.stack([(outside(points + d) - outside(points - d)) / (2 * step) for d in np.eye(3) * step], axis=-1)
    steep = np.linalg.norm(slope, axis=-1)
    return outside(points) / steep, slope / steep[..., None]
