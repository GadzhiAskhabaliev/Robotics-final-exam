"""UR3 parameters from the exam Task 2 table (Standard DH, I = 0)."""

from __future__ import annotations

import numpy as np

# What is inside: a DH list of 6 rows (one per UR3 joint) with link lengths (a, d),
# twist angles (alpha), link masses (mass), and center-of-mass coordinates (CoM).
# At the bottom, the gravity vector is G = [0, 0, -9.81].
# The inertia tensor I is not in the table, because the exam sets it to zero.
# a [m], d [m], alpha [rad], mass [kg], CoM [m] in link frame
DH = [
    (0.0, 0.1519, np.pi / 2, 2.0, np.array([0.0, -0.02, 0.0])),
    (-0.24365, 0.0, 0.0, 3.42, np.array([0.13, 0.0, 0.1157])),
    (-0.21325, 0.0, 0.0, 1.26, np.array([0.05, 0.0, 0.0238])),
    (0.0, 0.11235, np.pi / 2, 0.8, np.array([0.0, 0.0, 0.01])),
    (0.0, 0.08535, -np.pi / 2, 0.8, np.array([0.0, 0.0, 0.01])),
    (0.0, 0.0819, 0.0, 0.35, np.array([0.0, 0.0, -0.02])),
]

G = np.array([0.0, 0.0, -9.81])
