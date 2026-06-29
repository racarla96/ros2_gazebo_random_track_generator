"""Closed Catmull-Rom spline sampling and self-intersection detection."""

import numpy as np


def generate_control_points(n, r_min, r_max, irregularity, rng):
    """
    Generate n control points in angular order inside a ring [r_min, r_max].
    irregularity in [0, 1] controls radial perturbation strength.
    """
    base_angles = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    jitter = rng.uniform(-np.pi / n * 0.4, np.pi / n * 0.4, n)
    angles = np.sort(base_angles + jitter)

    base_r = (r_min + r_max) / 2.0
    half_range = (r_max - r_min) / 2.0
    radii = base_r + rng.uniform(-half_range, half_range, n) * irregularity
    radii = np.clip(radii, r_min, r_max)

    return np.column_stack([radii * np.cos(angles), radii * np.sin(angles)])


def sample_catmull_rom(ctrl_pts, num_samples):
    """
    Sample a closed uniform Catmull-Rom spline through ctrl_pts.
    Returns an array of shape (num_samples_actual, 2).
    """
    n = len(ctrl_pts)
    sps = max(2, num_samples // n)

    segments = []
    for i in range(n):
        p0 = ctrl_pts[(i - 1) % n]
        p1 = ctrl_pts[i]
        p2 = ctrl_pts[(i + 1) % n]
        p3 = ctrl_pts[(i + 2) % n]

        t = np.linspace(0.0, 1.0, sps, endpoint=False)
        t2 = t * t
        t3 = t2 * t

        seg = 0.5 * (
            2.0 * p1
            + (-p0 + p2) * t[:, None]
            + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2[:, None]
            + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3[:, None]
        )
        segments.append(seg)

    return np.vstack(segments)


def has_self_intersection(points, tol=1e-9):
    """
    Return True if the closed polygon formed by points self-intersects.
    Uses a vectorized per-row sweep: for each segment i, test it against
    all non-adjacent segments j > i+1 in one numpy call.
    """
    n = len(points)
    next_pts = np.roll(points, -1, axis=0)
    d = next_pts - points  # segment direction vectors, shape (n, 2)

    for i in range(n - 2):
        j_start = i + 2
        # Segment 0 and segment n-1 share point 0 — skip that pair
        j_end = n - 1 if i == 0 else n

        if j_start >= j_end:
            continue

        dx = points[j_start:j_end, 0] - points[i, 0]
        dy = points[j_start:j_end, 1] - points[i, 1]

        dj0 = d[j_start:j_end, 0]
        dj1 = d[j_start:j_end, 1]

        denom = d[i, 0] * dj1 - d[i, 1] * dj0
        mask = np.abs(denom) > tol

        if not np.any(mask):
            continue

        safe = np.where(mask, denom, 1.0)
        t = (dx * dj1 - dy * dj0) / safe
        u = (dx * d[i, 1] - dy * d[i, 0]) / safe

        eps = 1e-9
        if np.any(mask & (t > eps) & (t < 1.0 - eps) & (u > eps) & (u < 1.0 - eps)):
            return True

    return False
