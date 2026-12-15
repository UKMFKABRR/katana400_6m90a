"""Cartesian motion shapes and joint-space timing for the Katana motion GUI."""
import math

import numpy as np

# conservative joint speeds [rad/s] (real maxima: 2.2, 1.19, 1.19, 2.2, 2.2)
JOINT_SPEED = np.array([1.0, 0.55, 0.55, 1.0, 1.0])

PLANES = {
    'Horizontal (X-Y)': (np.array([1.0, 0, 0]), np.array([0, 1.0, 0])),
    'Vertical (Y-Z)': (np.array([0, 1.0, 0]), np.array([0, 0, 1.0])),
    'Vertical (X-Z)': (np.array([1.0, 0, 0]), np.array([0, 0, 1.0])),
}


def circle(center, size, plane, n=16):
    """n+1 points on a circle (diameter = size), starting and ending at the same point."""
    u, v = PLANES[plane]
    r = size / 2.0
    return [center + r * math.cos(t) * u + r * math.sin(t) * v
            for t in np.linspace(0, 2 * math.pi, n + 1)]


def figure8(center, size, plane, n=24):
    """n+1 points on a figure 8 (lemniscate of Gerono), width = size, starting at the center."""
    u, v = PLANES[plane]
    a = size / 2.0
    return [center + a * math.sin(t) * u + a * math.sin(t) * math.cos(t) * v
            for t in np.linspace(0, 2 * math.pi, n + 1)]


def square(center, size, plane, n_side=4):
    u, v = PLANES[plane]
    h = size / 2.0
    corners = [(-h, -h), (h, -h), (h, h), (-h, h), (-h, -h)]
    pts = []
    for (a0, b0), (a1, b1) in zip(corners[:-1], corners[1:]):
        for s in np.linspace(0, 1, n_side, endpoint=False):
            pts.append(center + (a0 + s * (a1 - a0)) * u + (b0 + s * (b1 - b0)) * v)
    pts.append(center + corners[-1][0] * u + corners[-1][1] * v)
    return pts


SHAPES = {'Circle': circle, 'Figure 8': figure8, 'Square': square}


def segment_durations(joint_points, total_time=None, speed=1.0):
    """Time for each segment between joint_points.

    Each segment gets at least enough time for the slowest joint (with margin for the spline
    peak velocity). If total_time is given, the time is spread over the segments in proportion
    to their length, but never below that minimum.
    """
    q = np.array(joint_points)
    deltas = np.abs(np.diff(q, axis=0))
    minimum = np.maximum(0.15, 1.6 * np.max(deltas / (JOINT_SPEED * speed), axis=1))
    if total_time is None:
        return list(minimum)
    weights = np.linalg.norm(deltas, axis=1) + 1e-6
    wanted = total_time * weights / weights.sum()
    return list(np.maximum(wanted, minimum))


def solve_path(kin, xyz_points, q_start, pitch=None, max_jump=0.6, attempts=12):
    """IK for every point, each starting from the previous solution so the arm moves smoothly.

    The first point is tried from several arm configurations (elbow up/down, ...) until one
    gives a path without sudden joint flips. Returns (joint_points, None) or (None, error).
    """
    error = None
    rng = np.random.default_rng(0)
    for attempt in range(attempts):
        start = np.array(q_start, dtype=float) if attempt == 0 else rng.uniform(kin.lower, kin.upper)
        joints, error = _solve_from(kin, xyz_points, start, pitch, max_jump, restarts=20 if attempt == 0 else 0)
        if joints is not None:
            return joints, None
        if error.startswith('Point 1 '):
            break  # the start point itself is unreachable
    return None, error


def _solve_from(kin, xyz_points, q0, pitch, max_jump, restarts):
    joints = []
    q = q0
    for i, p in enumerate(xyz_points):
        sol, _, ok = kin.ik(p, q, pitch, restarts=restarts if i == 0 else 0)
        if not ok and i > 0:
            sol, _, ok = kin.ik(p, q, pitch, restarts=10)
        if not ok:
            return None, (f'Point {i + 1} of {len(xyz_points)} ({p[0] * 1000:.0f}, {p[1] * 1000:.0f}, '
                          f'{p[2] * 1000:.0f} mm) is out of reach. Make the shape smaller, move the center, '
                          f'or switch "keep tool angle" off.')
        if i > 0 and np.max(np.abs(sol - q)) > max_jump:
            return None, (f'The arm would have to flip between points {i} and {i + 1} '
                          f'(joint limit or singularity, e.g. arm fully stretched). '
                          f'Try another center, plane or size.')
        joints.append(sol)
        q = sol
    return joints, None
