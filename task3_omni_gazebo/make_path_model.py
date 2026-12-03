#!/usr/bin/env python3
"""Build a static SDF model with red spheres along a trajectory (for Gazebo viz)."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from trajectories import circle, rectangle, snake


def build(name: str, path: np.ndarray, out: Path, step: int = 8):
    pts = path[::step]
    visuals = []
    for i, (x, y) in enumerate(pts):
        visuals.append(
            f"""
      <visual name="p{i}">
        <pose>{x:.4f} {y:.4f} 0.03 0 0 0</pose>
        <geometry><sphere><radius>0.04</radius></sphere></geometry>
        <material>
          <ambient>0.95 0.15 0.1 1</ambient>
          <diffuse>0.95 0.15 0.1 1</diffuse>
        </material>
      </visual>"""
        )
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="path_{name}">
    <static>true</static>
    <link name="link">
      <inertial><mass>0.01</mass>
        <inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
{''.join(visuals)}
    </link>
  </model>
</sdf>
"""
    out.write_text(sdf)
    print("wrote", out, "points", len(pts))


def main():
    root = Path(__file__).resolve().parent / "gazebo" / "models"
    for name, fn in [("circle", circle), ("rectangle", rectangle), ("snake", snake)]:
        d = root / f"path_{name}"
        d.mkdir(parents=True, exist_ok=True)
        (d / "model.config").write_text(
            f"""<?xml version="1.0"?>
<model>
  <name>path_{name}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
</model>
"""
        )
        build(name, fn(), d / "model.sdf")


if __name__ == "__main__":
    main()
