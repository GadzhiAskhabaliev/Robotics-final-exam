"""Lecture statics: force/moment propagation tip → base."""

from __future__ import annotations

import sympy as sp

from dh import link_transforms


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
