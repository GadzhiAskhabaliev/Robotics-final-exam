"""4-DoF exam arm — modified DH (Craig / lecture).

Lecture table form:  i | α_{i-1} | a_{i-1} | d_i | θ_i

Figure (brief): hanging 4R arm.
  - J1 about vertical z0
  - J2 about horizontal z1  → α0 = ±π/2  (axes MUST be perpendicular)
  - J3 about the vertical column (z2)
  - J4 about horizontal z3 at the bottom of L1
  - Tool frame {5}: same orientation as {4} (⁴R5 = I), tip offset L2 along x4

Corrected table (old bug: α0 = 0 made z0 ∥ z1, so τ1 ≡ τ2):

  i | a_{i-1} | α_{i-1} | d_i | θ_i
  1 | 0       | -π/2    | 0   | q1
  2 | 0       |  π/2    | 0   | q2
  3 | 0       | -π/2    | L1  | q3
  4 | 0       |  0      | 0   | q4
  5 | L2      |  0      | 0   | 0     ← fixed tool (a5 = L2)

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
        (0, -sp.pi / 2, 0, q1),
        (0, sp.pi / 2, 0, q2),
        (0, -sp.pi / 2, L1, q3),
        (0, 0, 0, q4),
    ]
    tool = (L2, 0, 0, 0)  # ⁴R5 = I, tip offset along x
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
