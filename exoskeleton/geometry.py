"""Planar support geometry in SI units."""

import numpy as np
from scipy.spatial import ConvexHull, QhullError


def contact_hull(contacts):
    """Return counterclockwise hull vertices, or an empty array if degenerate."""
    points = np.asarray(contacts, dtype=float)
    if points.shape == (0,):
        points = points.reshape(0, 2)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("contacts must be finite xy pairs")
    if len(points) < 3:
        return np.empty((0, 2))
    try:
        return points[ConvexHull(points).vertices]
    except QhullError:
        return np.empty((0, 2))


def static_margin(contacts, com_xy):
    """Signed Euclidean distance to hull boundary, or None for invalid support."""
    point = np.asarray(com_xy, dtype=float)
    if point.shape != (2,) or not np.isfinite(point).all():
        raise ValueError("CoM must be a finite xy pair")
    hull = contact_hull(contacts)
    if not len(hull):
        return None
    edges = np.roll(hull, -1, axis=0) - hull
    offset = point - hull
    fraction = np.sum(offset * edges, axis=1) / np.sum(edges**2, axis=1)
    closest = hull + np.clip(fraction, 0, 1)[:, None] * edges
    distance = float(np.min(np.linalg.norm(point - closest, axis=1)))
    inside = np.all(edges[:, 0] * offset[:, 1] >= edges[:, 1] * offset[:, 0])
    return distance if inside else -distance


def capture_point(position, velocity, height, gravity=9.81):
    """Linear inverted pendulum diagnostic on a level plane."""
    position = np.asarray(position, dtype=float)
    velocity = np.asarray(velocity, dtype=float)
    if position.shape != (2,) or velocity.shape != (2,):
        raise ValueError("position and velocity must be xy pairs")
    if not np.isfinite([*position, *velocity, height, gravity]).all():
        raise ValueError("capture-point inputs must be finite")
    if height <= 0 or gravity <= 0:
        raise ValueError("height and gravity must be positive")
    return position + velocity * np.sqrt(height / gravity)
