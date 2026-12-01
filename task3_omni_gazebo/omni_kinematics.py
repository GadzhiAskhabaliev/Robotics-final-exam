"""3-wheel omni FK/IK — lecture Mobile Robots (exam Task 3)."""

from __future__ import annotations

import numpy as np

# Eurobot numbers from the lecture
R_WHEEL = 0.027
L = 0.1719


def ik_matrix(l: float = L):
    c30 = np.cos(np.pi / 6)
    c60 = np.cos(np.pi / 3)
    return np.array(
        [
            [c30, -c60, -l],
            [0.0, 1.0, -l],
            [-c30, -c60, -l],
        ]
    )


def inverse_kinematics(vx, vy, omega, r=R_WHEEL, l=L):
    """Body twist → wheel angular rates."""
    v = ik_matrix(l) @ np.array([vx, vy, omega], dtype=float)
    return v / r


def forward_kinematics(w1, w2, w3, r=R_WHEEL, l=L):
    """Wheel rates → body twist."""
    M = ik_matrix(l) / r
    return np.linalg.inv(M) @ np.array([w1, w2, w3], dtype=float)


def body_to_world(vx_b, vy_b, omega, theta):
    c, s = np.cos(theta), np.sin(theta)
    vx_w = c * vx_b - s * vy_b
    vy_w = s * vx_b + c * vy_b
    return vx_w, vy_w, omega
