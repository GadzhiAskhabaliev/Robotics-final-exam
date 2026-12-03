"""Lecture statics: force/moment propagation tip → base."""

from __future__ import annotations

import sympy as sp

from dh import link_transforms, symbols_robot


def force_propagation(q, L, force):
    fx, fy, fz = force
    As = link_transforms(q, L)

    f = sp.Matrix([fx, fy, fz])
    n = sp.zeros(3, 1)
    zhat = sp.Matrix([0, 0, 1])
    taus = {}

    for k in range(5, 0, -1):
        A = As[k - 1]
        R, P = A[:3, :3], A[:3, 3]
        f_prev = sp.simplify(R * f)
        n_prev = sp.simplify(R * n + P.cross(f_prev))
        if k <= 4:
            taus[k] = sp.simplify(n_prev.dot(zhat))
        f, n = f_prev, n_prev

    return sp.Matrix([taus[1], taus[2], taus[3], taus[4]])


def jacobian_transpose(q, L):
    """J^T from virtual work: tau = J^T f  →  extract coeff matrix via sympy."""
    _, _, force = symbols_robot()
    tau = force_propagation(q, L, force)
    # In jacobian_transpose, SymPy separates the robot's geometry from the force
    # variables by extracting the coefficients in front of fx, fy, and fz.
    # This gives a 4-by-3 sensitivity table J^T, where each row shows how much
    # leverage a motor feels from forces in the X, Y, and Z directions.
    return sp.simplify(tau.jacobian(list(force)))
