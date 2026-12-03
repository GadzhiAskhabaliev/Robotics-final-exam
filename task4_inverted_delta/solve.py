#!/usr/bin/env python3
"""Task 4 — workspace and paths from the MuJoCo Mechanism-1 robot."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from delta_model import L1, L2, RA, RC, helix_3d, triangle_2d, validate_path
from sim_robot import SimDelta

ROOT = Path(__file__).resolve().parent
FRAMES = ROOT / "frames"


def main():
    FRAMES.mkdir(exist_ok=True)
    print("MuJoCo model: model/delta_mech1.xml")
    print(f"  Mechanism 1  L1={L1} L2={L2} ra={RA} rc={RC}")

    sim = SimDelta()
    cloud = sim.workspace(8)
    print(f"sim workspace points: {len(cloud)}")
    print(
        f"  x∈[{cloud[:,0].min():.4f},{cloud[:,0].max():.4f}]  "
        f"y∈[{cloud[:,1].min():.4f},{cloud[:,1].max():.4f}]  "
        f"z∈[{cloud[:,2].min():.4f},{cloud[:,2].max():.4f}]"
    )
    np.save(FRAMES / "workspace_sim.npy", cloud)

    path2d, path3d = triangle_2d(), helix_3d()
    print("triangle IK", len(validate_path(path2d)), "helix IK", len(validate_path(path3d)))

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=6, c=cloud[:, 2], cmap="viridis", alpha=0.7)
    ax.set_title("4.1 workspace — MuJoCo Mechanism 1")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
    fig.tight_layout(); fig.savefig(FRAMES / "workspace_cloud.png", dpi=140); plt.close(fig)

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=2, c="lightgray", alpha=0.35)
    ax.plot(path2d[:, 0], path2d[:, 1], path2d[:, 2], "r-", lw=2, label="triangle")
    ax.set_title("4.2 triangle inside the sim workspace")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]"); ax.legend()
    fig.tight_layout(); fig.savefig(FRAMES / "traj_2d_triangle.png", dpi=140); plt.close(fig)

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=2, c="lightgray", alpha=0.35)
    ax.plot(path3d[:, 0], path3d[:, 1], path3d[:, 2], "b-", lw=2, label="helix")
    ax.set_title("4.3 helix inside the sim workspace")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]"); ax.legend()
    fig.tight_layout(); fig.savefig(FRAMES / "traj_3d_helix.png", dpi=140); plt.close(fig)
    print("saved", FRAMES)


if __name__ == "__main__":
    main()
