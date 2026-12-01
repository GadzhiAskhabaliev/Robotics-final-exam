"""Lecture Newton–Euler for UR3. Exam: inertia I = 0 → N = 0."""

from __future__ import annotations

import numpy as np

from ur3_params import DH, G


def _dh(a, d, alpha, theta):
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array(
        [
            [ct, -st, 0.0, a],
            [st * ca, ct * ca, -sa, -sa * d],
            [st * sa, ct * sa, ca, ca * d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def adjacent_transforms(q):
    return [_dh(a, d, alpha, q[i]) for i, (a, d, alpha, _m, _c) in enumerate(DH)]


def newton_euler(q, qd=None, qdd=None, gravity=None):
    """Joint torques τ (6,). Default: static gravity (qd = qdd = 0)."""
    q = np.asarray(q, dtype=float).reshape(6)
    qd = np.zeros(6) if qd is None else np.asarray(qd, dtype=float).reshape(6)
    qdd = np.zeros(6) if qdd is None else np.asarray(qdd, dtype=float).reshape(6)
    g = G if gravity is None else np.asarray(gravity, dtype=float)

    As = adjacent_transforms(q)
    zhat = np.array([0.0, 0.0, 1.0])
    n = 6

    omega = [np.zeros(3) for _ in range(n + 1)]
    omegad = [np.zeros(3) for _ in range(n + 1)]
    vdot = [np.zeros(3) for _ in range(n + 1)]
    vdot[0] = -g

    Pc = [DH[i][4].astype(float) for i in range(n)]
    mass = [DH[i][3] for i in range(n)]
    F = [np.zeros(3) for _ in range(n + 1)]
    N = [np.zeros(3) for _ in range(n + 1)]

    # Outward: base → tip
    for i in range(n):
        R_child_parent = As[i][:3, :3].T
        omega[i + 1] = R_child_parent @ omega[i] + qd[i] * zhat
        omegad[i + 1] = (
            R_child_parent @ omegad[i]
            + np.cross(R_child_parent @ omega[i], qd[i] * zhat)
            + qdd[i] * zhat
        )
        vdot[i + 1] = R_child_parent @ (
            np.cross(omegad[i], As[i][:3, 3])
            + np.cross(omega[i], np.cross(omega[i], As[i][:3, 3]))
            + vdot[i]
        )
        P_c = Pc[i]
        vdot_c = (
            np.cross(omegad[i + 1], P_c)
            + np.cross(omega[i + 1], np.cross(omega[i + 1], P_c))
            + vdot[i + 1]
        )
        F[i + 1] = mass[i] * vdot_c
        N[i + 1] = np.zeros(3)

    # Inward: tip → base
    f = [np.zeros(3) for _ in range(n + 2)]
    nn = [np.zeros(3) for _ in range(n + 2)]
    tau = np.zeros(n)
    for i in range(n, 0, -1):
        if i == n:
            f_next = np.zeros(3)
            n_next = np.zeros(3)
            R_i_ip1 = np.eye(3)
            P_ip1 = np.zeros(3)
        else:
            R_i_ip1 = As[i][:3, :3]
            f_next = f[i + 1]
            n_next = nn[i + 1]
            P_ip1 = As[i][:3, 3]
        f[i] = R_i_ip1 @ f_next + F[i]
        nn[i] = (
            N[i]
            + R_i_ip1 @ n_next
            + np.cross(Pc[i - 1], F[i])
            + np.cross(P_ip1, R_i_ip1 @ f_next)
        )
        tau[i - 1] = float(nn[i] @ zhat)

    return tau
