"""4-DoF arm — modified DH (Craig)."""

from __future__ import annotations

import sympy as sp


def symbols_robot():
    q = sp.symbols("q1:5", real=True)
    L1, L2 = sp.symbols("L1 L2", positive=True)
    fx, fy, fz = sp.symbols("f_x f_y f_z", real=True)
    return q, (L1, L2), (fx, fy, fz)


def dh_rows(q, L):
    q1, q2, q3, q4 = q
    L1, L2 = L
    joints = [
        # a, alpha, d, theta
        (0, -sp.pi / 2, 0, q1),
        (0, sp.pi / 2, 0, q2),
        (0, -sp.pi / 2, L1, q3),
        (0, 0, 0, q4),
    ]
    tool = (L2, 0, 0, 0)
    return joints, tool


def modified_dh_matrix(a, alpha, d, theta):
    ca, sa = sp.cos(alpha), sp.sin(alpha)
    ct, st = sp.cos(theta), sp.sin(theta)
    return sp.Matrix(
        [
            [ct, -st, 0, a],
            [st * ca, ct * ca, -sa, -sa * d],
            [st * sa, ct * sa, ca, ca * d],
            [0, 0, 0, 1],
        ]
    )


def link_transforms(q, L):
    joints, tool = dh_rows(q, L)
    As = [modified_dh_matrix(*row) for row in joints]
    As.append(modified_dh_matrix(*tool))
    return As
