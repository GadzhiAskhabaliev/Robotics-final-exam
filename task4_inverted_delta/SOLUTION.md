# Task 4 — Inverted Delta workspace

Exam PDF **Task 4** (Mechanism **1**).

| symbol | value |
|--------|-------|
| base ring | $100$ mm |
| $L_1$ | $60$ mm |
| $L_2$ | $108$ mm |
| $r_a$ | $134.46$ mm |
| $r_c$ | $29.45$ mm |
| $\theta$ | $[0^\circ,\ 90^\circ]$ |

## 4.1 Forward kinematics + point cloud

1. From joint angles $(\theta_1,\theta_2,\theta_3)$ compute elbow points $B_i$ (arm folds inward, platform below).
2. Platform offsets $u_i$ at radius $r_c$.
3. EE pose $P$ = lower intersection of three spheres of radius $L_2$ centered at $B_i - u_i$.
4. Sample a grid over $\theta_i$ → **workspace point cloud**.

![workspace](frames/workspace_cloud.png)

## 4.2 One 2D trajectory

Planar **circle** in $XY$ at fixed $z\approx -0.11$ m, fully inside the cloud (checked with IK).

![traj2d](frames/traj_2d_circle.png)

## 4.3 One 3D trajectory

Vertical **helix** (2 turns, $z$ from $\approx -0.10$ to $-0.12$ m), inside the cloud.

![traj3d](frames/traj_3d_helix.png)

## Code

```bash
cd task4_inverted_delta
python3 solve.py
```

`delta_fk.py` — FK / IK / cloud · `trajectories.py` — circle + helix · `solve.py` — plots
