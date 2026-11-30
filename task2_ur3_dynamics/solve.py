#!/usr/bin/env python3
"""Task 2 — UR3 dynamic force analysis (Newton–Euler, lecture).

Exam table: inertia matrices = 0 → N_i = 0.
Default run: static gravity (q̇ = q̈ = 0).
"""

from __future__ import annotations

import numpy as np

from newton_euler import newton_euler


def main():
    q = np.array([0.0, -np.pi / 4, np.pi / 3, -np.pi / 2, np.pi / 2, 0.0])
    tau_g = newton_euler(q)
    print("Configuration q [rad]:")
    print(q)
    print("\nStatic gravity torques τ = G(q) [N·m]  (qd=qdd=0, I=0):")
    print(tau_g)

    # Example dynamic sample
    qd = np.array([0.2, -0.1, 0.3, 0.0, -0.2, 0.1])
    qdd = np.array([0.5, 0.0, -0.4, 0.2, 0.0, 0.0])
    tau = newton_euler(q, qd, qdd)
    print("\nSample dynamic τ [N·m] with nonzero qd, qdd (I still 0):")
    print(tau)


if __name__ == "__main__":
    main()
