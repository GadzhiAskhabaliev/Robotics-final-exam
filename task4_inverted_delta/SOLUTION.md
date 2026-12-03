# Task 4 — Delta in MuJoCo (one model only)

All results below are for **one** closed-chain Delta robot:

- model file: `model/delta_closed.xml`
- kinematics: `delta_model.py` (same numbers as the XML)
- live motion: `animate_sim.py` → `delta_sim_gifs/`

Simulator: **MuJoCo**. Model: FlexPicker-style closed-chain Delta (`model/SOURCE.txt`).

## 4.1 Workspace point cloud (FK)

Sample motor angles → FK → EE cloud.

![workspace](frames/workspace_cloud.png)

## 4.2 2D trajectory — circle

Same model; path inside the cloud (IK-checked).

![traj2d](frames/traj_2d_circle.png)

Live in MuJoCo:

![circle live](delta_sim_gifs/delta_circle_live.gif)

## 4.3 3D trajectory — helix

![traj3d](frames/traj_3d_helix.png)

Live in MuJoCo:

![helix live](delta_sim_gifs/delta_helix_live.gif)

## Run

```bash
cd task4_inverted_delta
python3 solve.py         # cloud + path plots
python3 animate_sim.py   # MuJoCo GIFs
```

## Files to open on defense

| File | What |
|------|------|
| `delta_model.py` | FK / IK / cloud / paths |
| `model/delta_closed.xml` | MuJoCo robot |
| `frames/workspace_cloud.png` | 4.1 |
| `frames/traj_2d_circle.png` | 4.2 plot |
| `frames/traj_3d_helix.png` | 4.3 plot |
| `delta_sim_gifs/*.gif` | live drawing |
