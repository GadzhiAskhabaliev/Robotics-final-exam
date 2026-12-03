#!/usr/bin/env python3
"""Animate UR3 moving from home to the Task 2 demo pose (stick FK)."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

from newton_euler import adjacent_transforms, newton_euler

ROOT = Path(__file__).resolve().parent
FRAMES = ROOT / "frames"

# Same demo configuration as solve.py / SOLUTION.md
Q_HOME = np.zeros(6)
Q_DEMO = np.array([0.0, -np.pi / 4, np.pi / 3, -np.pi / 2, np.pi / 2, 0.0])


def fk_joints(q: np.ndarray) -> np.ndarray:
    """Base + 6 joint origins in world frame, shape (7, 3)."""
    T = np.eye(4)
    pts = [T[:3, 3].copy()]
    for A in adjacent_transforms(q):
        T = T @ A
        pts.append(T[:3, 3].copy())
    return np.asarray(pts)


def main():
    FRAMES.mkdir(exist_ok=True)
    n = 48
    alphas = np.linspace(0.0, 1.0, n)
    # ease-in-out
    s = 0.5 - 0.5 * np.cos(np.pi * alphas)
    qs = (1.0 - s)[:, None] * Q_HOME + s[:, None] * Q_DEMO

    tau_final = newton_euler(Q_DEMO)

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    (line,) = ax.plot([], [], [], "o-", color="#1f4e79", lw=3, ms=6)
    (tip,) = ax.plot([], [], [], "o", color="#c0392b", ms=8)
    title = ax.set_title("")

    lim = 0.55
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(0.0, 0.7)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.view_init(elev=22, azim=-60)

    def update(i):
        P = fk_joints(qs[i])
        line.set_data(P[:, 0], P[:, 1])
        line.set_3d_properties(P[:, 2])
        tip.set_data([P[-1, 0]], [P[-1, 1]])
        tip.set_3d_properties([P[-1, 2]])
        pct = 100.0 * s[i]
        title.set_text(
            f"UR3 → demo pose  ({pct:.0f}%)\n"
            f"q=[{', '.join(f'{v:.2f}' for v in qs[i])}]\n"
            f"τ final = [{', '.join(f'{t:.2f}' for t in tau_final)}] N·m"
        )
        return line, tip, title

    anim = FuncAnimation(fig, update, frames=n, interval=60, blit=False)
    out = FRAMES / "ur3_to_demo_pose.gif"
    anim.save(out, writer=PillowWriter(fps=16))
    plt.close(fig)

    # also save final still
    P = fk_joints(Q_DEMO)
    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(P[:, 0], P[:, 1], P[:, 2], "o-", color="#1f4e79", lw=3, ms=6)
    ax.plot([P[-1, 0]], [P[-1, 1]], [P[-1, 2]], "o", color="#c0392b", ms=8)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(0.0, 0.7)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.view_init(elev=22, azim=-60)
    ax.set_title(
        "UR3 demo pose\n"
        f"τ = [{', '.join(f'{t:.2f}' for t in tau_final)}] N·m"
    )
    fig.tight_layout()
    still = FRAMES / "ur3_demo_pose.png"
    fig.savefig(still, dpi=140)
    plt.close(fig)

    print("saved", out)
    print("saved", still)
    print("tau(demo) =", tau_final)


if __name__ == "__main__":
    main()
