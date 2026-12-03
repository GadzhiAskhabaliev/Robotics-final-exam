"""Lecture Newton–Euler for UR3 (Standard DH from exam slide, I = 0)."""

from __future__ import annotations

import numpy as np

from ur3_params import DH, G


def _standard_dh(a, d, alpha, theta):
    """Build a 4x4 transformation matrix (rotation + link offset) from Standard DH parameters."""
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
    """Create the list of 6 transformation matrices for the current joint angles q."""
    return [_standard_dh(a, d, alpha, q[i]) for i, (a, d, alpha, _m, _c) in enumerate(DH)]


def newton_euler(q, qd=None, qdd=None, gravity=None):
    """Compute the 6 motor torques tau using the two-pass Newton-Euler algorithm.
    By default, joint velocities (qd) and accelerations (qdd) are zero (static gravity pose).
    """
    q = np.asarray(q, dtype=float).reshape(6)
    qd = np.zeros(6) if qd is None else np.asarray(qd, dtype=float).reshape(6)
    qdd = np.zeros(6) if qdd is None else np.asarray(qdd, dtype=float).reshape(6)
    g = G if gravity is None else np.asarray(gravity, dtype=float)

    As = adjacent_transforms(q)
    z0 = np.array([0.0, 0.0, 1.0])
    n = 6

    # Initialize arrays for angular velocity, angular acceleration, and linear acceleration
    omega = [np.zeros(3) for _ in range(n + 1)]
    omegad = [np.zeros(3) for _ in range(n + 1)]
    vdot = [np.zeros(3) for _ in range(n + 1)]

    # Standard textbook trick: set base acceleration to -g so gravity propagates to all links automatically
    vdot[0] = -g

    Pc = [DH[i][4].astype(float) for i in range(n)]  # Center of Mass vectors
    mass = [DH[i][3] for i in range(n)]              # Link masses
    F = [np.zeros(3) for _ in range(n + 1)]          # Forces at each link's Center of Mass
    N = [np.zeros(3) for _ in range(n + 1)]          # Rotational inertia moments (zero since I = 0)

    # PASS 1 (Outward: base -> tip)
    # Walk from joint 1 to joint 6 to find the acceleration and gravity/inertial force on each link
    for i in range(n):
        R_prev_curr = As[i][:3, :3]
        R_curr_prev = R_prev_curr.T
        r_prev_curr = R_curr_prev @ As[i][:3, 3]

        # Propagate angular velocity and acceleration to the next link
        omega[i + 1] = R_curr_prev @ (omega[i] + qd[i] * z0)
        omegad[i + 1] = R_curr_prev @ (
            omegad[i] + qdd[i] * z0 + np.cross(omega[i], qd[i] * z0)
        )

        # Compute linear acceleration of the joint, then shift it to the link's Center of Mass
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

        # Newton's second law (F = m * a) at the Center of Mass; rotational torque N is 0 because I = 0
        F[i + 1] = mass[i] * vdot_c
        N[i + 1] = np.zeros(3)

    # PASS 2 (Inward: tip -> base)
    # Walk backward from joint 6 to joint 1 to sum all forces and lever-arm moments onto each motor
    f = [np.zeros(3) for _ in range(n + 2)]
    mu = [np.zeros(3) for _ in range(n + 2)]
    tau = np.zeros(n)

    for i in range(n, 0, -1):
        R_curr_prev = As[i - 1][:3, :3].T
        r_prev_curr = R_curr_prev @ As[i - 1][:3, 3]
        if i == n:
            # No external force or moment beyond the last link (joint 6)
            R_curr_next = np.eye(3)
            f_next = np.zeros(3)
            mu_next = np.zeros(3)
        else:
            R_curr_next = As[i][:3, :3]
            f_next = f[i + 1]
            mu_next = mu[i + 1]

        # Add the current link's force to the force coming from the outer links
        f[i] = R_curr_next @ f_next + F[i]

        # Sum moments from the outer joint and the lever arms of the forces
        mu[i] = (
            N[i]
            + R_curr_next @ mu_next
            - np.cross(f[i], r_prev_curr + Pc[i - 1])
            + np.cross(R_curr_next @ f_next, Pc[i - 1])
        )

        # Project the total joint moment onto the motor's rotation axis to get the final torque tau
        z_joint = R_curr_prev @ z0
        tau[i - 1] = float(mu[i] @ z_joint)

    return tau
