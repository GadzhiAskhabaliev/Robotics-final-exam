"""3-wheel omni FK/IK from the Mobile Robots lecture (exam Task 3).

Lecture:
  [v1]   [ cos(π/6)  -cos(π/3)  -l ] [Vx]
  [v2] = [ 0          1         -l ] [Vy]
  [v3]   [-cos(π/6)  -cos(π/3)  -l ] [ω ]

  ω_wheel = v / R_wheel

  Forward: [Vx,Vy,ω]^T = J_inv @ ω_wheel   (then rotate to world by Rz(θ))
"""

from __future__ import annotations

import numpy as np

# Eurobot numbers from the lecture (can change for Gazebo model)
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
    """Body twist → wheel angular rates ω1,ω2,ω3."""
    v = ik_matrix(l) @ np.array([vx, vy, omega], dtype=float)
    return v / r


def forward_kinematics(w1, w2, w3, r=R_WHEEL, l=L):
    """Wheel rates → body twist (robot frame)."""
    M = ik_matrix(l) / r
    return np.linalg.inv(M) @ np.array([w1, w2, w3], dtype=float)


def body_to_world(vx_b, vy_b, omega, theta):
    c, s = np.cos(theta), np.sin(theta)
    # lecture multiplies by Rz-like matrix for world velocity
    vx_w = c * vx_b - s * vy_b
    vy_w = s * vx_b + c * vy_b
    return vx_w, vy_w, omega
