"""Exam Task 4.2 / 4.3 — one 2D and one 3D path inside the reachable workspace."""

from __future__ import annotations

import numpy as np

from delta_fk import inverse


def circle_2d(n: int = 120, radius: float = 0.012, z: float = -0.110) -> np.ndarray:
    """Task 4.2 — planar circle (constant z) in XY."""
    t = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), np.full(n, z)])


def helix_3d(
    n: int = 160,
    radius: float = 0.010,
    z0: float = -0.100,
    z1: float = -0.122,
    turns: float = 2.0,
) -> np.ndarray:
    """Task 4.3 — vertical helix (3D)."""
    t = np.linspace(0.0, 2 * np.pi * turns, n)
    z = np.linspace(z0, z1, n)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), z])


def validate_path(path: np.ndarray) -> np.ndarray:
    """Return joint angles along path; raises if any pose is unreachable."""
    thetas = []
    for p in path:
        thetas.append(inverse(*p))
    return np.asarray(thetas, float)
