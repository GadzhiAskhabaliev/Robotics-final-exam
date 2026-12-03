#!/usr/bin/env python3
"""Task 4 — one MuJoCo Delta: FK workspace + 2D circle + 3D helix."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from delta_model import (
    LOWER_ARM,
    Q_MAX,
    Q_MIN,
    circle_2d,
    helix_3d,
    upper_arm_length,
    validate_path,
    workspace_point_cloud,
)

ROOT = Path(__file__).resolve().parent
FRAMES = ROOT / "frames"


def main():
    FRAMES.mkdir(exist_ok=True)
    print("Model: MuJoCo delta_closed.xml (same as live GIFs)")
    print(f"  upper≈{upper_arm_length:.4f} m  forearm={LOWER_ARM:.4f} m  θ∈[{Q_MIN},{Q_MAX}] rad")

    cloud = workspace_point_cloud(n_joint=14)
    print(f"workspace points: {len(cloud)}")
    print(
        f"  x∈[{cloud[:,0].min():.3f},{cloud[:,0].max():.3f}]  "
        f"y∈[{cloud[:,1].min():.3f},{cloud[:,1].max():.3f}]  "
        f"z∈[{cloud[:,2].min():.3f},{cloud[:,2].max():.3f}]"
    )

    path2d = circle_2d()
    path3d = helix_3d()
    th2 = validate_path(path2d)
    th3 = validate_path(path3d)
    print(f"2D circle OK ({len(th2)} poses), 3D helix OK ({len(th3)} poses)")

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=2, c=cloud[:, 2], cmap="viridis", alpha=0.35)
    ax.set_title("Task 4.1 — workspace (FK of MuJoCo Delta)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    fig.tight_layout()
    fig.savefig(FRAMES / "workspace_cloud.png", dpi=140)
    plt.close(fig)

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=1, c="lightgray", alpha=0.25)
    ax.plot(path2d[:, 0], path2d[:, 1], path2d[:, 2], "r-", lw=2, label="2D circle")
    ax.set_title("Task 4.2 — 2D circle inside workspace")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.legend()
    fig.tight_layout()
    fig.savefig(FRAMES / "traj_2d_circle.png", dpi=140)
    plt.close(fig)

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=1, c="lightgray", alpha=0.25)
    ax.plot(path3d[:, 0], path3d[:, 1], path3d[:, 2], "b-", lw=2, label="3D helix")
    ax.set_title("Task 4.3 — 3D helix inside workspace")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.legend()
    fig.tight_layout()
    fig.savefig(FRAMES / "traj_3d_helix.png", dpi=140)
    plt.close(fig)

    print("saved", FRAMES / "workspace_cloud.png")
    print("saved", FRAMES / "traj_2d_circle.png")
    print("saved", FRAMES / "traj_3d_helix.png")


if __name__ == "__main__":
    main()
