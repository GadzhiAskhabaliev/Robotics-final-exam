"""Geometric Jacobian (base frame) and static torques τ = Jᵀ F."""

from __future__ import annotations

import sympy as sp

from dh import transforms


def geometric_jacobian(q, L):
    """6x4 geometric Jacobian for 4 revolute joints, base frame.

    Tip = origin of frame 5. Axis of joint i = z-axis of frame (i-1).
    """
    Ts = transforms(q, L)  # T1..T4, T5
    o_n = Ts[4][:3, 3]
    frames_for_axes = [sp.eye(4), Ts[0], Ts[1], Ts[2]]  # frames 0..3

    J = sp.zeros(6, 4)
    for i, T_im1 in enumerate(frames_for_axes):
        z = T_im1[:3, 2]
        o = T_im1[:3, 3]
        J[:3, i] = z.cross(o_n - o)
        J[3:, i] = z
    return sp.simplify(J)


def wrench_base_from_frame5(T5, fx, fy, fz):
    """Pure force given in frame 5 → 6-wrench in base: F0 = [R5 f5; 0]."""
    R = T5[:3, :3]
    f0 = R * sp.Matrix([fx, fy, fz])
    return sp.Matrix.vstack(f0, sp.zeros(3, 1))


def joint_torques(q, L, force):
    fx, fy, fz = force
    Ts = transforms(q, L)
    J = geometric_jacobian(q, L)
    F0 = wrench_base_from_frame5(Ts[-1], fx, fy, fz)
    tau = sp.simplify(J.T * F0)
    return tau, J, F0
