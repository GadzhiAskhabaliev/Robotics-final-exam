#!/usr/bin/env python3
"""Task 1 — lecture force propagation + J^T from tau."""

from __future__ import annotations

import sympy as sp

from dh import dh_rows, symbols_robot
from statics import force_propagation, jacobian_transpose


def main():
    q, L, force = symbols_robot()
    joints, tool = dh_rows(q, L)

    print("DH")
    for i, (a, alpha, d, theta) in enumerate(joints, start=1):
        print(f"  {i}: a={a}, alpha={alpha}, d={d}, theta={theta}")
    print(f"  5(tool): a={tool[0]}, alpha={tool[1]}, d={tool[2]}, theta={tool[3]}")

    tau = force_propagation(q, L, force)
    print("\ntau (lecture propagation)")
    sp.pprint(tau)

    JT = jacobian_transpose(q, L)
    print("\nJ^T = d(tau)/d(force)  [4x3, tip force → joint torques]")
    sp.pprint(JT)


if __name__ == "__main__":
    main()
