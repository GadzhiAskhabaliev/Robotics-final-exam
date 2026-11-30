"""UR3 parameters from the final-exam Task 2 slide."""

from __future__ import annotations

import numpy as np

# Slide columns: a [m], d [m], alpha [rad]  (classic-style listing per joint)
# Mass [kg], CoM in link frame [m], inertia given as 0 on the slide.
DH = [
    # a, d, alpha, mass, com_xyz
    (0.0, 0.1519, np.pi / 2, 2.0, np.array([0.0, -0.02, 0.0])),
    (-0.24365, 0.0, 0.0, 3.42, np.array([0.13, 0.0, 0.1157])),
    (-0.21325, 0.0, 0.0, 1.26, np.array([0.05, 0.0, 0.0238])),
    (0.0, 0.11235, np.pi / 2, 0.8, np.array([0.0, 0.0, 0.01])),
    (0.0, 0.08535, -np.pi / 2, 0.8, np.array([0.0, 0.0, 0.01])),
    (0.0, 0.0819, 0.0, 0.35, np.array([0.0, 0.0, -0.02])),
]

G = np.array([0.0, 0.0, -9.81])  # gravity in base frame
