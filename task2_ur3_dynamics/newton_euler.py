"""Lecture Newton–Euler for UR3 (Standard DH from exam slide, I = 0)."""

from __future__ import annotations

import numpy as np

from ur3_params import DH, G


def _standard_dh(a, d, alpha, theta):
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def adjacent_transforms(q):
    return [_standard_dh(a, d, alpha, q[i]) for i, (a, d, alpha, _m, _c) in enumerate(DH)]


def newton_euler(q, qd=None, qdd=None, gravity=None):
    """Joint torques tau (6,). Default: static gravity (qd = qdd = 0)."""
    q = np.asarray(q, dtype=float).reshape(6)
    qd = np.zeros(6) if qd is None else np.asarray(qd, dtype=float).reshape(6)
    qdd = np.zeros(6) if qdd is None else np.asarray(qdd, dtype=float).reshape(6)
    g = G if gravity is None else np.asarray(gravity, dtype=float)

    As = adjacent_transforms(q)
    z0 = np.array([0.0, 0.0, 1.0])
    n = 6

    omega = [np.zeros(3) for _ in range(n + 1)]
    omegad = [np.zeros(3) for _ in range(n + 1)]
    vdot = [np.zeros(3) for _ in range(n + 1)]
    vdot[0] = -g

    Pc = [DH[i][4].astype(float) for i in range(n)]
    mass = [DH[i][3] for i in range(n)]
    F = [np.zeros(3) for _ in range(n + 1)]
    N = [np.zeros(3) for _ in range(n + 1)]

    # Outward: base -> tip
    for i in range(n):
        R_prev_curr = As[i][:3, :3]
        R_curr_prev = R_prev_curr.T
        r_prev_curr = R_curr_prev @ As[i][:3, 3]

        omega[i + 1] = R_curr_prev @ (omega[i] + qd[i] * z0)
        omegad[i + 1] = R_curr_prev @ (
            omegad[i] + qdd[i] * z0 + np.cross(omega[i], qd[i] * z0)
        )
        vdot[i + 1] = (
            R_curr_prev @ vdot[i]
            + np.cross(omegad[i + 1], r_prev_curr)
            + np.cross(omega[i + 1], np.cross(omega[i + 1], r_prev_curr))
        )
        vdot_c = (
            vdot[i + 1]
            + np.cross(omegad[i + 1], Pc[i])
            + np.cross(omega[i + 1], np.cross(omega[i + 1], Pc[i]))
        )
        F[i + 1] = mass[i] * vdot_c
        N[i + 1] = np.zeros(3)

    # Inward: tip -> base
    f = [np.zeros(3) for _ in range(n + 2)]
    mu = [np.zeros(3) for _ in range(n + 2)]
    tau = np.zeros(n)

    for i in range(n, 0, -1):
        R_curr_prev = As[i - 1][:3, :3].T
        r_prev_curr = R_curr_prev @ As[i - 1][:3, 3]
        if i == n:
            R_curr_next = np.eye(3)
            f_next = np.zeros(3)
            mu_next = np.zeros(3)
        else:
            R_curr_next = As[i][:3, :3]
            f_next = f[i + 1]
            mu_next = mu[i + 1]

        f[i] = R_curr_next @ f_next + F[i]
        mu[i] = (
            N[i]
            + R_curr_next @ mu_next
            - np.cross(f[i], r_prev_curr + Pc[i - 1])
            + np.cross(R_curr_next @ f_next, Pc[i - 1])
        )
        z_joint = R_curr_prev @ z0
        tau[i - 1] = float(mu[i] @ z_joint)

    return tau
