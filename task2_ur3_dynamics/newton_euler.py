"""Iterative Newton–Euler for UR3 (lecture Manipulator Dynamics).

Exam slide gives CiI = 0 for all links → N_i = 0 (no rotational inertia).
Outward: ω, ω̇, v̇, v̇_c, F
Inward:  f, n, τ_i = n_i · ẑ
"""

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
    """A_i = ^{i-1}_i T for i=1..6 (modified DH from the exam table)."""
    return [_dh(a, d, alpha, q[i]) for i, (a, d, alpha, _m, _c) in enumerate(DH)]


def newton_euler(q, qd=None, qdd=None, gravity=None):
    """Return joint torques τ (6,). Default: static gravity (qd=qdd=0)."""
    q = np.asarray(q, dtype=float).reshape(6)
    qd = np.zeros(6) if qd is None else np.asarray(qd, dtype=float).reshape(6)
    qdd = np.zeros(6) if qdd is None else np.asarray(qdd, dtype=float).reshape(6)
    g = G if gravity is None else np.asarray(gravity, dtype=float)

    As = adjacent_transforms(q)
    # R_i^{i-1} from A_i; also need ^{i}_{i+1}R = (^{i}_{i+1} from A_{i+1})^T wait:
    # A_i = ^{i-1}_i T → ^{i-1}_i R = A_i[:3,:3]
    # ^{i}_{i-1}R = A_i[:3,:3].T
    # ^{i}_{i+1}R = A_{i+1}[:3,:3].T ? No: A_{i+1}=^{i}_{i+1}T so ^{i}_{i+1}R = A_{i+1}[:3,:3]
    # lecture uses ^{i}_{i+1}R for outward? outward uses ^{i}_{i+1}R = A_{i+1}[:3,:3].T for mapping from i to i+1
    # ^{i+1}_i R * v_i : A_{i+1}[:3,:3].T @ v

    zhat = np.array([0.0, 0.0, 1.0])
    n = 6

    omega = [np.zeros(3) for _ in range(n + 1)]
    omegad = [np.zeros(3) for _ in range(n + 1)]
    vdot = [np.zeros(3) for _ in range(n + 1)]
    vdot[0] = -g  # base linear accel so gravity appears as in lecture (0 v̇_0 = g Ŷ in their 2R; here -g in world Z)
    # Lecture 2R used 0 v̇_0 = g Ŷ_0. For UR3 vertical Z up, use v̇_0 = -G so F = m v̇_c includes gravity.

    Pc = [DH[i][4].astype(float) for i in range(n)]  # CoM in link frame i+1... link i CoM in frame i
    mass = [DH[i][3] for i in range(n)]
    P_next = [As[i][:3, 3].astype(float) for i in range(n)]  # origin of i+1? A_i translation is ^{i-1}P_i
    # For link i (1-indexed), ^{i}P_{i+1} = translation of A_{i+1} = As[i][:3,3]
    # ^{i}P_{Ci} = CoM of link i expressed in frame i = from exam: given in link frame

    F = [np.zeros(3) for _ in range(n + 1)]
    N = [np.zeros(3) for _ in range(n + 1)]  # all zero inertia → N=0 after compute too if ω terms vanish with I=0

    # Outward i: 0 → 5  (build quantities for links 1..6)
    for i in range(n):
        R_im1_i = As[i][:3, :3]  # ^{i-1}_i R
        R_i_im1 = R_im1_i.T  # ^{i}_{i-1}R
        # lecture: ^{i+1}ω_{i+1} = ^{i}_{i+1}R (^{i}ω_i + …) with ^{i}_{i+1}R mapping i→i+1
        # Using index: going to link i+1 from link i:
        # ^{i+1}ω = ^{i+1}_i R * ^{i}ω + qd_{i+1} ẑ
        # ^{i+1}_i R = A_{i+1}[:3,:3].T when A_{i+1}=^{i}_{i+1}T → yes R.T of A_{i+1}
        # Here loop variable i means creating link (i+1) from link i (0-based link index i)
        R_next_from_curr = As[i][:3, :3].T  # ^{i}_{i-1} wait WRONG
        # At iteration i (0-based), we compute omega[i+1] from omega[i]
        # Joint index = i+1, A_{i+1} = As[i] = ^{i}_{i+1}? 
        # As[0]=A1=^{0}_1 T. When i=0: omega[1] from omega[0], joint 1.
        # ^{1}ω_1 = ^{1}_0 R * ^{0}ω_0 + qd1 * ẑ_1
        # ^{1}_0 R = A1[:3,:3].T
        R_child_parent = As[i][:3, :3].T  # ^{i+1}_i R
        omega[i + 1] = R_child_parent @ omega[i] + qd[i] * zhat
        omegad[i + 1] = (
            R_child_parent @ omegad[i]
            + np.cross(R_child_parent @ omega[i], qd[i] * zhat)
            + qdd[i] * zhat
        )
        P = As[i][:3, 3]  # ^{i}P_{i+1}? For A_{i+1}=^{i}_{i+1}, P=^{i}P_{i+1}
        # v̇_{i+1} = R (ω̇_i × P + ω_i × (ω_i × P) + v̇_i)
        vdot[i + 1] = R_child_parent @ (
            np.cross(omegad[i], As[i][:3, 3])
            + np.cross(omega[i], np.cross(omega[i], As[i][:3, 3]))
            + vdot[i]
        )
        # CoM accel of link i+1 in frame i+1
        P_c = Pc[i]
        vdot_c = (
            np.cross(omegad[i + 1], P_c)
            + np.cross(omega[i + 1], np.cross(omega[i + 1], P_c))
            + vdot[i + 1]
        )
        F[i + 1] = mass[i] * vdot_c
        N[i + 1] = np.zeros(3)  # I = 0 on the exam slide

    # Inward i: 6 → 1
    f = [np.zeros(3) for _ in range(n + 2)]
    nn = [np.zeros(3) for _ in range(n + 2)]
    tau = np.zeros(n)
    for i in range(n, 0, -1):
        # i from 6..1; link i
        if i == n:
            f_next = np.zeros(3)
            n_next = np.zeros(3)
            R_i_ip1 = np.eye(3)
            P_ip1 = np.zeros(3)
        else:
            R_i_ip1 = As[i][:3, :3]  # ^{i}_{i+1}R = A_{i+1}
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
