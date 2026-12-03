# Task 4 — Inverted Delta, Mechanism 1, in MuJoCo

One robot. Parameters are the exam slide (mechanism **1**), and the motion is the MuJoCo model `model/delta_mech1.xml`.

| | |
|--|--|
| base ring | $100$ mm |
| $L_1$ | $60$ mm |
| $L_2$ | $108$ mm |
| $r_a$ | $134.46$ mm |
| $r_c$ | $29.45$ mm |
| $\theta$ | $[0^\circ,\ 90^\circ]$ |

Closed chain: 3 motor hinges, 3 forearms, platform that only translates. The red stroke is a capsule trail in the MuJoCo scene, under the pen, not a drawing on the picture.

## 4.1 Workspace

The cloud is the platform position MuJoCo reaches on a joint grid (`sim_robot.py`).

![workspace](frames/workspace_cloud.png)

It is small: $L_1 = 60$ mm is short next to $r_a - r_c$.

## 4.2 One 2D path

Equilateral triangle inside that cloud. IK in `delta_model.py`, motion in MuJoCo.

![triangle](frames/traj_2d_triangle.png)

![triangle gif](frames/mujoco_triangle.gif)

## 4.3 One 3D path

Helix inside the same cloud.

![helix](frames/traj_3d_helix.png)

![helix gif](frames/mujoco_helix.gif)

## Run

```bash
cd task4_inverted_delta
python3 solve.py
python3 animate_sim.py
```

Open `model/delta_mech1.xml` (the robot) and `delta_model.py` (`forward`, `triangle_2d`, `helix_3d`).
