#!/usr/bin/env python3
"""Task 5 — Delta IK on circle / triangle / spiral + print sample angles."""

from __future__ import annotations

import numpy as np

from delta_ik import inverse_geometric
from trajectories import circle, spiral, triangle


def main():
    for name, path in [
        ("circle", circle()),
        ("triangle", triangle()),
        ("spiral", spiral()),
    ]:
        th = np.stack([inverse_geometric(*p) for p in path])
        print(f"{name}: n={len(path)}  θ[deg] start={np.round(np.degrees(th[0]), 2)}  mid={np.round(np.degrees(th[len(th)//2]), 2)}")


if __name__ == "__main__":
    main()
