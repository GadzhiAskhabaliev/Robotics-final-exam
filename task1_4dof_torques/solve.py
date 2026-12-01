#!/usr/bin/env python3
"""Task 1 — lecture force propagation only."""

from __future__ import annotations

import sympy as sp

from dh import dh_rows, symbols_robot
from statics import force_propagation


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


if __name__ == "__main__":
    main()
