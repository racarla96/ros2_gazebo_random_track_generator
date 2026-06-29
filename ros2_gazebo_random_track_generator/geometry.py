"""Geometric computations: arc length, tangents, yaw, curvature, normals, borders."""

import numpy as np


def compute_arc_length(points):
    """
    Cumulative arc length for a closed curve.
    Returns (s, total_length) where s[i] is the distance from point 0 to point i.
    """
    # Closing segment: points[-1] → points[0]
    diffs = np.diff(points, axis=0, append=points[:1])
    seg_lens = np.linalg.norm(diffs, axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg_lens[:-1])])
    return s, float(np.sum(seg_lens))


def compute_tangents(points):
    """Unit tangent vectors via central differences on a closed curve."""
    fwd = np.roll(points, -1, axis=0) - np.roll(points, 1, axis=0)
    norms = np.linalg.norm(fwd, axis=1, keepdims=True)
    norms = np.where(norms < 1e-12, 1.0, norms)
    return fwd / norms


def compute_yaw(tangents):
    """Yaw angle (radians) from tangent vectors."""
    return np.arctan2(tangents[:, 1], tangents[:, 0])


def compute_curvature(points, tangents):
    """
    Signed discrete curvature (positive = turning left / CCW).
    Uses the cross product of the first and second discrete derivatives.
    """
    prev_pts = np.roll(points, 1, axis=0)
    next_pts = np.roll(points, -1, axis=0)
    d2 = next_pts - 2.0 * points + prev_pts

    dx = tangents[:, 0]
    dy = tangents[:, 1]
    d2x = d2[:, 0]
    d2y = d2[:, 1]

    return (dx * d2y - dy * d2x) / (dx ** 2 + dy ** 2 + 1e-12) ** 1.5


def compute_normals(tangents):
    """Left-pointing unit normals (90° CCW rotation of tangent)."""
    return np.column_stack([-tangents[:, 1], tangents[:, 0]])


def compute_borders(center, normals, half_width):
    """Left and right border point arrays."""
    return center + normals * half_width, center - normals * half_width


def scale_points(points, factor):
    """Scale all points uniformly around the origin."""
    return points * factor


def total_length(points):
    """Total arc length of a closed curve."""
    diffs = np.diff(points, axis=0, append=points[:1])
    return float(np.sum(np.linalg.norm(diffs, axis=1)))
