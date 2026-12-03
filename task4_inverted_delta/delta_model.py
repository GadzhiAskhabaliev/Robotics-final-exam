"""Inverted Delta — Mechanism 1 (exam PDF Task 4).

Parameters (mm → m):
  base ring = 100 mm (drawing only)
  L1 = 60 mm, L2 = 108 mm
  ra = 134.46 mm (base joint radius)
  rc = 29.45 mm (platform joint radius)
  θ ∈ [0°, 90°]
"""

from __future__ import annotations

import math
from typing import Optional

import numpy as np

# Mechanism 1 [m]
BASE_RING = 0.100
L1 = 0.060
L2 = 0.108
RA = 0.13446
RC = 0.02945
THETA_MIN = 0.0
THETA_MAX = math.pi / 2
PHIS = np.deg2rad([0.0, 120.0, 240.0])


def elbows(thetas: np.ndarray) -> np.ndarray:
    """Elbow points Bi for joint angles θ (inward fold, platform below)."""
    out = []
    for th, ph in zip(thetas, PHIS):
        r = RA - L1 * math.cos(th)
        out.append([r * math.cos(ph), r * math.sin(ph), -L1 * math.sin(th)])
    return np.asarray(out, float)


def forward(thetas) -> Optional[np.ndarray]:
    """FK: (θ1,θ2,θ3) → platform center P, or None if unreachable."""
    thetas = np.asarray(thetas, float)
    J = []
    for th, ph in zip(thetas, PHIS):
        r = RA - L1 * math.cos(th)
        Bi = np.array([r * math.cos(ph), r * math.sin(ph), -L1 * math.sin(th)])
        ui = np.array([RC * math.cos(ph), RC * math.sin(ph), 0.0])
        J.append(Bi - ui)
    J = np.asarray(J)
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
    ey = ey / n
    ez = np.cross(ex, ey)
    j = float(np.dot(ey, v))
    if abs(j) < 1e-12:
        return None
    x = d / 2.0
    y = (float(np.dot(v, v)) - 2 * i * x) / (2 * j)
    z2 = L2 * L2 - x * x - y * y
    if z2 < 0:
        return None
    z = math.sqrt(z2)
    c0 = J[0]
    p1 = c0 + x * ex + y * ey + z * ez
    p2 = c0 + x * ex + y * ey - z * ez
    return p1 if p1[2] <= p2[2] else p2


def inverse(x: float, y: float, z: float) -> np.ndarray:
    """IK: platform center → (θ1,θ2,θ3) [rad]."""
    P = np.array([x, y, z], float)
    thetas = []
    for ph in PHIS:
        Ai = np.array([RA * math.cos(ph), RA * math.sin(ph), 0.0])
        Ci = P + np.array([RC * math.cos(ph), RC * math.sin(ph), 0.0])
        d = Ci - Ai
        rhs = 0.5 * (L2 * L2 - L1 * L1 - float(np.dot(d, d)))
        ur = np.array([math.cos(ph), math.sin(ph), 0.0])
        A = L1 * float(np.dot(d, ur))
        B = L1 * float(d[2])
        R = math.hypot(A, B)
        if R < 1e-12 or abs(rhs) > R + 1e-8:
            raise ValueError("unreachable")
        alpha = math.atan2(B, A)
        cos_psi = max(-1.0, min(1.0, rhs / R))
        psi = math.acos(cos_psi)
        cands = [alpha + psi, alpha - psi]
        best, besterr = None, 1e9
        for th in cands:
            th = (th + math.pi) % (2 * math.pi) - math.pi
            if th < THETA_MIN - 0.25 or th > THETA_MAX + 0.25:
                continue
            r = RA - L1 * math.cos(th)
            Bi = np.array([r * math.cos(ph), r * math.sin(ph), -L1 * math.sin(th)])
            err = abs(np.linalg.norm(Ci - Bi) - L2)
            if err < besterr:
                besterr, best = err, th
        if best is None or besterr > 1e-4:
            raise ValueError("unreachable")
        thetas.append(float(np.clip(best, THETA_MIN, THETA_MAX)))
    return np.asarray(thetas, float)


def workspace_point_cloud(n_per_joint: int = 18) -> np.ndarray:
    """Task 4.1 — sample FK over θ grid → reachable EE points."""
    grid = np.linspace(THETA_MIN, THETA_MAX, n_per_joint)
    pts = []
    for t1 in grid:
        for t2 in grid:
            for t3 in grid:
                p = forward([t1, t2, t3])
                if p is not None:
                    pts.append(p)
    return np.asarray(pts, float)


def triangle_2d(n: int = 150, side: float = 0.020, z: float = -0.115) -> np.ndarray:
    """One planar path inside Mechanism-1 workspace (exam 4.2)."""
    R = side / math.sqrt(3.0)
    verts = np.array(
        [
            [R, 0.0, z],
            [-0.5 * R, 0.5 * R * math.sqrt(3.0), z],
            [-0.5 * R, -0.5 * R * math.sqrt(3.0), z],
        ]
    )
    per = n // 3
    chunks = []
    for a, b in zip(verts, np.roll(verts, -1, axis=0)):
        t = np.linspace(0.0, 1.0, per, endpoint=False)[:, None]
        chunks.append((1.0 - t) * a + t * b)
    return np.vstack(chunks)


def helix_3d(
    n: int = 160,
    radius: float = 0.006,
    z0: float = -0.124,
    z1: float = -0.106,
    turns: float = 2.0,
) -> np.ndarray:
    """One spatial path inside Mechanism-1 workspace (exam 4.3)."""
    t = np.linspace(0.0, 2 * math.pi * turns, n)
    z = np.linspace(z0, z1, n)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), z])


def validate_path(path: np.ndarray) -> np.ndarray:
    return np.asarray([inverse(*p) for p in path], float)
