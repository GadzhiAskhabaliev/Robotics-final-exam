#!/usr/bin/env python3
"""Animate Delta link motion along circle / triangle / spiral."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from delta_ik import link_geometry
from trajectories import circle, spiral, triangle

try:
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
except ImportError as e:
    raise SystemExit(f"matplotlib required: {e}") from e

OUT = Path(__file__).resolve().parent / "frames"
OUT.mkdir(exist_ok=True)
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c"]


def draw_pose(ax, x, y, z, trail=None):
    B, A, P, _ = link_geometry(x, y, z)
    ax.cla()
    # base triangle
    base = np.vstack([B, B[0]])
    ax.plot(base[:, 0], base[:, 1], base[:, 2], "k-", lw=2)
    # platform
    plat = np.vstack([P, P[0]])
    ax.plot(plat[:, 0], plat[:, 1], plat[:, 2], "r-", lw=2)
    ax.scatter([x], [y], [z], c="r", s=30)
    for i in range(3):
        ax.plot(
            [B[i, 0], A[i, 0]],
            [B[i, 1], A[i, 1]],
            [B[i, 2], A[i, 2]],
            color=COLORS[i],
            lw=3,
        )
        ax.plot(
            [A[i, 0], P[i, 0]],
            [A[i, 1], P[i, 1]],
            [A[i, 2], P[i, 2]],
            color=COLORS[i],
            lw=2,
            ls="--",
        )
        ax.scatter([A[i, 0]], [A[i, 1]], [A[i, 2]], c=COLORS[i], s=25)
    if trail is not None and len(trail):
        tr = np.asarray(trail)
        ax.plot(tr[:, 0], tr[:, 1], tr[:, 2], "m-", lw=1, alpha=0.7)
    ax.set_xlim(-0.25, 0.25)
    ax.set_ylim(-0.25, 0.25)
    ax.set_zlim(-0.45, 0.05)
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")
    ax.view_init(elev=22, azim=-60)


def make_gif(name: str, path: np.ndarray, n_frames: int = 80, fps: int = 16):
    idx = np.linspace(0, len(path) - 1, n_frames).astype(int)
    fig = plt.figure(figsize=(6, 5))
    ax = fig.add_subplot(111, projection="3d")
    trail = []

    def update(frame):
        i = idx[frame]
        x, y, z = path[i]
        trail.append([x, y, z])
        draw_pose(ax, x, y, z, trail)
        ax.set_title(f"Delta IK — {name}")
        return []

    anim = FuncAnimation(fig, update, frames=n_frames, interval=1000 / fps)
    dest = OUT / f"{name}.gif"
    anim.save(dest, writer=PillowWriter(fps=fps))
    plt.close(fig)
    print("wrote", dest)


def main():
    paths = {
        "circle": circle(),
        "triangle": triangle(),
        "spiral": spiral(),
    }
    for name, path in paths.items():
        # verify IK along path
        for p in path[:: max(1, len(path) // 20)]:
            link_geometry(*p)
        make_gif(name, path)
        # static frame mid-path
        mid = path[len(path) // 2]
        fig = plt.figure(figsize=(6, 5))
        ax = fig.add_subplot(111, projection="3d")
        draw_pose(ax, *mid, trail=path[: len(path) // 2])
        ax.set_title(f"Delta IK — {name}")
        fig.savefig(OUT / f"{name}.png", dpi=140)
        plt.close(fig)
        print("wrote", OUT / f"{name}.png")


if __name__ == "__main__":
    main()
