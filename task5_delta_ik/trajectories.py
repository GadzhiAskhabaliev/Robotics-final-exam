"""Three EE curves for Delta IK: circle, triangle, spiral."""

from __future__ import annotations

import numpy as np


def circle(n=200, radius=0.05, z=-0.30, center=(0.0, 0.0)):
    t = np.linspace(0, 2 * np.pi, n)
    x = center[0] + radius * np.cos(t)
    y = center[1] + radius * np.sin(t)
    return np.column_stack([x, y, np.full(n, z)])


def triangle(n=210, scale=0.06, z=-0.30, center=(0.0, 0.0)):
    corners = np.array(
        [
            [center[0], center[1] + scale],
            [center[0] - scale * np.sqrt(3) / 2, center[1] - scale / 2],
            [center[0] + scale * np.sqrt(3) / 2, center[1] - scale / 2],
            [center[0], center[1] + scale],
        ]
    )
    pts = []
    per = n // 3
    for a, b in zip(corners[:-1], corners[1:]):
        s = np.linspace(0, 1, per, endpoint=False)
        pts.append((1 - s)[:, None] * a + s[:, None] * b)
    path = np.vstack(pts)
    return np.column_stack([path[:, 0], path[:, 1], np.full(len(path), z)])


def spiral(n=250, r0=0.01, r1=0.06, turns=2.5, z0=-0.28, z1=-0.34, center=(0.0, 0.0)):
    t = np.linspace(0, 2 * np.pi * turns, n)
    r = np.linspace(r0, r1, n)
    x = center[0] + r * np.cos(t)
    y = center[1] + r * np.sin(t)
    z = np.linspace(z0, z1, n)
    return np.column_stack([x, y, z])
