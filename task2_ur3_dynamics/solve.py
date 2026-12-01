#!/usr/bin/env python3
"""Task 2 — lecture Newton–Euler, I = 0."""

from __future__ import annotations

import numpy as np

from newton_euler import newton_euler


def main():
    q = np.array([0.0, -np.pi / 4, np.pi / 3, -np.pi / 2, np.pi / 2, 0.0])
    tau = newton_euler(q)
    print("q [rad] =", q)
    print("tau = G(q) [N·m] (qd=qdd=0, I=0) =", tau)


if __name__ == "__main__":
    main()
