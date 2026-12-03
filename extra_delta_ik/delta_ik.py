"""Delta robot IK — lecture Robotics 06 Parallel Robots (geometric + Weierstrass).

Notation from the slides:
  f  — base equilateral triangle side
  e  — moving platform side
  rf — upper arm length
  re — forearm (parallelogram) length
"""

from __future__ import annotations

import math

import numpy as np

# Demo geometry [m] — reachable workspace around z ≈ -0.30
F = 0.30
E = 0.08
RF = 0.18
RE = 0.35

WB = F / (2 * math.sqrt(3))
WP = E / (2 * math.sqrt(3))
A = WB - WP
B = math.sqrt(3) / 2 * (WP - WB)
C = 0.5 * (WP - WB)


def _solve_leg(K: float, Fcoef: float, G: float) -> float:
    """Solve K sinθ + F cosθ + G = 0 via t = tan(θ/2). Pick elbow-out branch."""
    # (G - F) t^2 + 2 K t + (G + F) = 0
    aa = G - Fcoef
    bb = 2 * K
    cc = G + Fcoef
    disc = bb * bb - 4 * aa * cc
    if disc < 0:
        raise ValueError("unreachable")
    # prefer the root that yields the usual hanging configuration
    roots = []
    for sign in (+1.0, -1.0):
        if abs(aa) < 1e-12:
            if abs(bb) < 1e-12:
                continue
            t = -cc / bb
        else:
            t = (-bb + sign * math.sqrt(disc)) / (2 * aa)
        theta = 2 * math.atan(t)
        roots.append(theta)
    if not roots:
        raise ValueError("unreachable")
    # choose angle with knee below base (sin θ > 0 in lecture frame) when possible
    roots.sort(key=lambda th: (-math.sin(th), abs(th)))
    return roots[0]


def inverse(x: float, y: float, z: float) -> np.ndarray:
    """Platform center → (θ1, θ2, θ3) [rad]. Lecture vector-loop / Weierstrass."""
    rf, re = RF, RE
    r2 = x * x + y * y + z * z

    # Leg 1
    K1 = 2 * rf * (y + A)
    F1 = 2 * z * rf
    G1 = r2 + A * A + rf * rf + 2 * y * A - re * re
    # slide writes K sin + F cos = G  ⇒  K sin + F cos - G = 0
    t1 = _solve_leg(K1, F1, -G1)

    # Leg 2
    K2 = -rf * (math.sqrt(3) * (x + B) + (y + C))
    F2 = 2 * z * rf
    G2 = r2 + B * B + C * C + rf * rf + 2 * (x * B + y * C) - re * re
    t2 = _solve_leg(K2, F2, -G2)

    # Leg 3
    K3 = rf * (math.sqrt(3) * (x - B) - (y + C))
    F3 = 2 * z * rf
    G3 = r2 + B * B + C * C + rf * rf + 2 * (-x * B + y * C) - re * re
    t3 = _solve_leg(K3, F3, -G3)

    return np.array([t1, t2, t3], dtype=float)


def inverse_geometric(x: float, y: float, z: float) -> np.ndarray:
    """Same IK via lecture geometric YZ-plane method (pages 53–58)."""

    def angle_yz(x0, y0, z0):
        y1 = -0.5 / math.sqrt(3) * F
        y0p = y0 - 0.5 / math.sqrt(3) * E
        a = (x0 * x0 + y0p * y0p + z0 * z0 + RF * RF - RE * RE - y1 * y1) / (2.0 * z0)
        b = (y1 - y0p) / z0
        disc = RF * RF * (b * b + 1) - (a + b * y1) ** 2
        if disc < 0:
            raise ValueError("unreachable")
        yj = (y1 - a * b - math.sqrt(disc)) / (b * b + 1)
        zj = a + b * yj
        return math.atan2(-zj, y1 - yj)

    c120, s120 = -0.5, math.sqrt(3) / 2
    t1 = angle_yz(x, y, z)
    t2 = angle_yz(x * c120 + y * s120, y * c120 - x * s120, z)
    t3 = angle_yz(x * c120 - y * s120, y * c120 + x * s120, z)
    return np.array([t1, t2, t3], dtype=float)


def base_joints() -> np.ndarray:
    """Bi coordinates (lecture)."""
    return np.array(
        [
            [0.0, -WB, 0.0],
            [math.sqrt(3) / 2 * WB, 0.5 * WB, 0.0],
            [-math.sqrt(3) / 2 * WB, 0.5 * WB, 0.0],
        ]
    )


def platform_joints(x: float, y: float, z: float) -> np.ndarray:
    """Pi absolute coordinates for platform center P."""
    return np.array(
        [
            [x, y - WP, z],
            [x + math.sqrt(3) / 2 * WP, y + 0.5 * WP, z],
            [x - math.sqrt(3) / 2 * WP, y + 0.5 * WP, z],
        ]
    )


def elbows(thetas: np.ndarray) -> np.ndarray:
    """Ai = Bi + Li(θi) from lecture vector L_i^B."""
    B = base_joints()
    t1, t2, t3 = thetas
    Lvec = np.array(
        [
            [0.0, -RF * math.cos(t1), -RF * math.sin(t1)],
            [
                math.sqrt(3) / 2 * RF * math.cos(t2),
                0.5 * RF * math.cos(t2),
                -RF * math.sin(t2),
            ],
            [
                -math.sqrt(3) / 2 * RF * math.cos(t3),
                0.5 * RF * math.cos(t3),
                -RF * math.sin(t3),
            ],
        ]
    )
    return B + Lvec


def link_geometry(x: float, y: float, z: float):
    """hips Bi, elbows Ai, ankles Pi, joint angles — for visualization."""
    th = inverse_geometric(x, y, z)  # stable geometric branch for drawing
    return base_joints(), elbows(th), platform_joints(x, y, z), th
