"""Single Delta model for Task 4 — geometry of model/delta_closed.xml (MuJoCo).

All of: FK, IK, workspace cloud, trajectories, and live sim use THIS robot.
"""

from __future__ import annotations

import math
from typing import Optional

import numpy as np

# --- numbers taken from model/delta_closed.xml ---
base_joint_pos = np.array(
    [[0.13, 0.0, 0.75], [-0.065, 0.1126, 0.75], [-0.065, -0.1126, 0.75]], float
)
motor_axis = np.array([[0.0, 1.0, 0.0], [-0.866, -0.5, 0.0], [0.866, -0.5, 0.0]], float)
upper_arm_local = np.array(
    [[0.12, 0.0, -0.17], [-0.06, 0.1039, -0.17], [-0.06, -0.1039, -0.17]], float
)
platform_site_local = np.array(
    [[0.07, 0.0, 0.0], [-0.035, 0.0606, 0.0], [-0.035, -0.0606, 0.0]], float
)
upper_arm_length = math.sqrt(0.12**2 + 0.17**2)
LOWER_ARM = 2.0 * upper_arm_length  # parallelogram / forearm length in the XML
Q_MIN, Q_MAX = -1.2, 0.8
for i in range(3):
    motor_axis[i] /= np.linalg.norm(motor_axis[i])


def rotate_about_axis(v, axis, theta):
    return (
        v * math.cos(theta)
        + np.cross(axis, v) * math.sin(theta)
        + axis * np.dot(axis, v) * (1.0 - math.cos(theta))
    )


def elbows(thetas) -> np.ndarray:
    thetas = np.asarray(thetas, float)
    return np.array(
        [
            base_joint_pos[i]
            + rotate_about_axis(upper_arm_local[i], motor_axis[i], thetas[i])
            for i in range(3)
        ]
    )


def forward(thetas) -> Optional[np.ndarray]:
    """FK: motor angles → platform center (lower intersection of 3 spheres)."""
    B = elbows(thetas)
    J = B - platform_site_local  # sphere centers so |P - Ji| = LOWER_ARM
    u = J[1] - J[0]
    v = J[2] - J[0]
    d = np.linalg.norm(u)
    if d < 1e-12:
        return None
    ex = u / d
    i = float(np.dot(ex, v))
    ey = v - i * ex
    n = np.linalg.norm(ey)
    if n < 1e-12:
        return None
    ey /= n
    ez = np.cross(ex, ey)
    j = float(np.dot(ey, v))
    if abs(j) < 1e-12:
        return None
    x = d / 2.0
    y = (float(np.dot(v, v)) - 2 * i * x) / (2 * j)
    z2 = LOWER_ARM**2 - x * x - y * y
    if z2 < 0:
        return None
    z = math.sqrt(z2)
    c0 = J[0]
    p1 = c0 + x * ex + y * ey + z * ez
    p2 = c0 + x * ex + y * ey - z * ez
    # hanging platform (below base)
    return p1 if p1[2] <= p2[2] else p2


def ik_error(arm_id, q, platform_pos):
    elbow = base_joint_pos[arm_id] + rotate_about_axis(
        upper_arm_local[arm_id], motor_axis[arm_id], q
    )
    site = platform_pos + platform_site_local[arm_id]
    return np.linalg.norm(elbow - site) - LOWER_ARM


def solve_arm(arm_id, platform_pos, q_hint):
    qs = np.linspace(Q_MIN, Q_MAX, 121)
    fs = np.array([ik_error(arm_id, q, platform_pos) for q in qs])
    roots = []
    for k in range(len(qs) - 1):
        if fs[k] * fs[k + 1] > 0:
            continue
        lo, hi, flo = qs[k], qs[k + 1], fs[k]
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            fmid = ik_error(arm_id, mid, platform_pos)
            if flo * fmid <= 0:
                hi = mid
            else:
                lo, flo = mid, fmid
        roots.append(0.5 * (lo + hi))
    if roots:
        return min(roots, key=lambda q: abs(q - q_hint))
    return float(qs[int(np.argmin(np.abs(fs)))])


def ik(x, y, z, q_hint=None) -> np.ndarray:
    """IK: platform center → motor angles."""
    P = np.array([x, y, z], float)
    hint = np.zeros(3) if q_hint is None else np.asarray(q_hint, float)
    q = np.array([solve_arm(i, P, hint[i]) for i in range(3)])
    for i in range(3):
        if abs(ik_error(i, q[i], P)) > 1e-3:
            raise ValueError("unreachable")
    return q


inverse = ik  # alias


def reachable(x, y, z, tol=1e-3) -> bool:
    try:
        q = ik(x, y, z)
        return all(abs(ik_error(i, q[i], np.array([x, y, z]))) < tol for i in range(3))
    except ValueError:
        return False


def workspace_point_cloud(n_joint: int = 14) -> np.ndarray:
    """Task 4.1 — sample motor angles → FK → EE cloud (same robot as MuJoCo)."""
    grid = np.linspace(Q_MIN, Q_MAX, n_joint)
    pts = []
    for t1 in grid:
        for t2 in grid:
            for t3 in grid:
                p = forward([t1, t2, t3])
                if p is not None:
                    pts.append(p)
    return np.asarray(pts, float)


def circle_2d(n: int = 120, radius: float = 0.08, z: float = 0.28) -> np.ndarray:
    """Task 4.2 — planar circle inside this model's workspace."""
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), np.full(n, z)])


def helix_3d(
    n: int = 160,
    radius: float = 0.06,
    z0: float = 0.24,
    z1: float = 0.36,
    turns: float = 2.0,
) -> np.ndarray:
    """Task 4.3 — vertical helix inside this model's workspace."""
    t = np.linspace(0, 2 * np.pi * turns, n)
    z = np.linspace(z0, z1, n)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), z])


def validate_path(path: np.ndarray) -> np.ndarray:
    qs = []
    hint = np.zeros(3)
    for p in path:
        hint = ik(*p, q_hint=hint)
        qs.append(hint)
    return np.asarray(qs, float)
