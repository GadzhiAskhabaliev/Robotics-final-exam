#!/usr/bin/env python3
"""Task 3: rectangle / circle / snake, heading = path tangent, lecture omni IK."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from omni_kinematics import inverse_kinematics

try:
    import matplotlib.pyplot as plt
except ImportError:
    plt = None


def rectangle(n=400):
    corners = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.0, 0.0]])
    pts = []
    for a, b in zip(corners[:-1], corners[1:]):
        t = np.linspace(0, 1, n // 4, endpoint=False)
        pts.append((1 - t)[:, None] * a + t[:, None] * b)
    return np.vstack(pts)


def circle(n=400, radius=2.0):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.stack([radius * np.cos(t), radius * np.sin(t)], axis=1)


def snake(n=400):
    x = np.linspace(0, 4, n)
    y = 0.5 * np.sin(np.pi * x)
    return np.stack([x, y], axis=1)


def _is_closed(path, tol=1e-6):
    return float(np.linalg.norm(path[0] - path[-1])) < tol


def path_deltas(path):
    """Segment vectors; closed paths wrap, open paths repeat the last step."""
    if _is_closed(path):
        return np.diff(path, axis=0, append=path[:1])
    d = np.diff(path, axis=0)
    return np.vstack([d, d[-1]])


def tangent_heading(path):
    d = path_deltas(path)
    return np.arctan2(d[:, 1], d[:, 0])


def world_twist(path, heading, dt=0.05):
    d = path_deltas(path)
    vx_w, vy_w = d[:, 0] / dt, d[:, 1] / dt
    dth = np.diff(heading, append=heading[-1] if not _is_closed(path) else heading[0])
    dth = (dth + np.pi) % (2 * np.pi) - np.pi
    omega = dth / dt
    c, s = np.cos(heading), np.sin(heading)
    vx_b = c * vx_w + s * vy_w
    vy_b = -s * vx_w + c * vy_w
    return vx_b, vy_b, omega


def main():
    out = Path(__file__).resolve().parent / "frames"
    out.mkdir(exist_ok=True)
    for name, path in [("rectangle", rectangle()), ("circle", circle()), ("snake", snake())]:
        th = tangent_heading(path)
        vx, vy, w = world_twist(path, th)
        wheels = np.stack([inverse_kinematics(vx[i], vy[i], w[i]) for i in range(len(path))])
        np.savez(out / f"{name}.npz", path=path, heading=th, wheels=wheels)
        if plt is not None:
            fig, ax = plt.subplots(figsize=(5, 5))
            ax.plot(path[:, 0], path[:, 1], "r--", lw=2, label=name)
            step = max(1, len(path) // 24)
            for i in range(0, len(path), step):
                ax.arrow(
                    path[i, 0],
                    path[i, 1],
                    0.12 * np.cos(th[i]),
                    0.12 * np.sin(th[i]),
                    head_width=0.05,
                    color="b",
                    length_includes_head=True,
                )
            ax.set_aspect("equal")
            ax.grid(True)
            ax.set_title(f"{name} (heading = path tangent)")
            ax.legend()
            fig.savefig(out / f"{name}.png", dpi=140)
            plt.close(fig)
            print("wrote", out / f"{name}.png")
        print(name, "n=", len(path), "closed=", _is_closed(path), "wheel0=", np.round(wheels[0], 3))


if __name__ == "__main__":
    main()
