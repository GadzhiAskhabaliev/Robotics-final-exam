#!/usr/bin/env python3
"""Task 4 — inverted Delta: FK workspace + 2D circle + 3D helix."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

from delta_fk import BASE_RING, L1, L2, RA, RC, workspace_point_cloud
from trajectories import circle_2d, helix_3d, validate_path

ROOT = Path(__file__).resolve().parent
FRAMES = ROOT / "frames"


def main():
    FRAMES.mkdir(exist_ok=True)

    print("Mechanism 1 [m]")
    print(f"  base_ring={BASE_RING}, L1={L1}, L2={L2}, ra={RA}, rc={RC}")

    cloud = workspace_point_cloud(n_per_joint=16)
    print(f"workspace points: {len(cloud)}")
    print(
        f"  x∈[{cloud[:,0].min():.4f},{cloud[:,0].max():.4f}]  "
        f"y∈[{cloud[:,1].min():.4f},{cloud[:,1].max():.4f}]  "
        f"z∈[{cloud[:,2].min():.4f},{cloud[:,2].max():.4f}]"
    )

    path2d = circle_2d()
    path3d = helix_3d()
    th2 = validate_path(path2d)
    th3 = validate_path(path3d)
    print(f"2D circle poses OK: {len(th2)}")
    print(f"3D helix  poses OK: {len(th3)}")
    print("sample θ_2D[0] [deg]:", np.rad2deg(th2[0]).round(1))
    print("sample θ_3D[0] [deg]:", np.rad2deg(th3[0]).round(1))

    # --- workspace cloud ---
    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=2, c=cloud[:, 2], cmap="viridis", alpha=0.35)
    ax.set_title("Task 4.1 — workspace point cloud (FK)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    fig.tight_layout()
    fig.savefig(FRAMES / "workspace_cloud.png", dpi=140)
    plt.close(fig)

    # --- 2D trajectory on cloud ---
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

    # --- 3D trajectory on cloud ---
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

    print("saved:", FRAMES / "workspace_cloud.png")
    print("saved:", FRAMES / "traj_2d_circle.png")
    print("saved:", FRAMES / "traj_3d_helix.png")


if __name__ == "__main__":
    main()
