"""4-DoF exam arm — modified DH (same convention as the lecture / midterm).

Lecture table form:  i | α_{i-1} | a_{i-1} | d_i | θ_i

Figure (brief / lecture p.21): hanging 4R arm, lengths L1 (column J2→J4),
L2 (J4→tip). Frame 5 is the tool frame where ⁵F is applied; ⁵N = 0.

DH assignment from the drawn frames (joint axes = z of the proximal frame):

  i | α_{i-1} | a_{i-1} | d_i | θ_i
  1 | 0       | 0       | 0   | q1
  2 | -π/2    | 0       | 0   | q2
  3 |  π/2    | 0       | L1  | q3
  4 | -π/2    | 0       | 0   | q4
  5 | 0       | 0       | L2  | 0     ← fixed tool frame

If the professor publishes an official table, replace `dh_rows()` only.
"""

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
        # a_{i-1}, alpha_{i-1}, d_i, theta_i
        (0, 0, 0, q1),
        (0, -sp.pi / 2, 0, q2),
        (0, sp.pi / 2, L1, q3),
        (0, -sp.pi / 2, 0, q4),
    ]
    tool = (0, 0, L2, 0)
    return joints, tool


def modified_dh_matrix(a, alpha, d, theta):
    """Craig modified-DH link transform (lecture / midterm fk.py)."""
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
    """Return list of adjacent transforms A_i = ^{i-1}_i T for i=1..5."""
    joints, tool = dh_rows(q, L)
    As = [modified_dh_matrix(*row) for row in joints]
    As.append(modified_dh_matrix(*tool))
    return As


def cumulative_transforms(q, L):
    """T_i = ^0_i T for i=1..5."""
    As = link_transforms(q, L)
    Ts = []
    T = sp.eye(4)
    for A in As:
        T = sp.simplify(T * A)
        Ts.append(T.copy())
    return Ts
