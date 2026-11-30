"""Static joint torques — lecture methods.

1) Force/moment propagation tip → base (Robotics_13)
2) τ = Jᵀ F

Modified-DH joint i rotates about z of frame {i-1}, so after mapping the
wrench into frame {i-1} we take τ_i = n · [0,0,1].
"""

from __future__ import annotations

import sympy as sp

from dh import cumulative_transforms, link_transforms


def force_propagation(q, L, force):
    """Lecture recursion; torques about modified-DH joint axes z_{i-1}."""
    fx, fy, fz = force
    As = link_transforms(q, L)  # A1..A5 with A_k = ^{k-1}_k T

    f = sp.Matrix([fx, fy, fz])  # in frame 5
    n = sp.zeros(3, 1)
    zhat = sp.Matrix([0, 0, 1])
    taus = {}

    # k = 5..1: map wrench from frame k into frame k-1 using A_k
    for k in range(5, 0, -1):
        A = As[k - 1]
        R = A[:3, :3]
        P = A[:3, 3]
        f_prev = sp.simplify(R * f)
        n_prev = sp.simplify(R * n + P.cross(f_prev))
        if k <= 4:
            # joint k axis = z_{k-1} = zhat in frame {k-1}
            taus[k] = sp.simplify(n_prev.dot(zhat))
        f, n = f_prev, n_prev

    return sp.Matrix([taus[1], taus[2], taus[3], taus[4]])


def geometric_jacobian_base(q, L):
    """6×4 geometric Jacobian in the base frame (revolute joints)."""
    Ts = cumulative_transforms(q, L)  # T1..T5
    o_n = Ts[4][:3, 3]
    axis_frames = [sp.eye(4), Ts[0], Ts[1], Ts[2]]  # frames 0..3
    J = sp.zeros(6, 4)
    for i, T_im1 in enumerate(axis_frames):
        z = T_im1[:3, 2]
        o = T_im1[:3, 3]
        J[:3, i] = z.cross(o_n - o)
        J[3:, i] = z
    return sp.simplify(J)


def torques_via_jacobian(q, L, force):
    """τ = Jᵀ F0 with ⁵F mapped to base: f0 = R5 ⁵F, m = 0."""
    fx, fy, fz = force
    Ts = cumulative_transforms(q, L)
    f0 = Ts[4][:3, :3] * sp.Matrix([fx, fy, fz])
    F0 = sp.Matrix.vstack(f0, sp.zeros(3, 1))
    J = geometric_jacobian_base(q, L)
    tau = sp.simplify(J.T * F0)
    return tau, J, F0
