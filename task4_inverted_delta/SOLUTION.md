# Task 4 — Delta workspace (one robot everywhere)

Everything uses the **same** closed-chain Delta: MuJoCo model `model/delta_closed.xml`  
(FlexPicker-style; see `model/SOURCE.txt`).

Geometry (from the XML): upper arm ≈ $0.208$ m, forearm ≈ $0.416$ m,  
motor range $\theta\in[-1.2,\ 0.8]$ rad.

## 4.1 Forward kinematics + point cloud

1. Motor angles $(\theta_1,\theta_2,\theta_3)$ → elbow points.  
2. EE = lower intersection of three spheres (forearm length).  
3. Sample a joint grid → **workspace point cloud**.

Code: `delta_model.forward` / `workspace_point_cloud`.

![workspace](frames/workspace_cloud.png)

## 4.2 One 2D trajectory

Planar **circle** inside that cloud (IK-checked on the **same** model).

![traj2d](frames/traj_2d_circle.png)

## 4.3 One 3D trajectory

Vertical **helix** inside the same cloud.

![traj3d](frames/traj_3d_helix.png)

## Live simulation (same model)

MuJoCo closed-chain sim: IK + PD on the three motors, EE draws the path.  
GIFs: [`delta_sim_gifs/`](delta_sim_gifs/).

### Circle

![delta circle live](delta_sim_gifs/delta_circle_live.gif)

### Helix

![delta helix live](delta_sim_gifs/delta_helix_live.gif)

## Code

```bash
cd task4_inverted_delta
python3 solve.py          # cloud + path plots (delta_model)
python3 animate_sim.py    # MuJoCo GIFs (same delta_model + delta_closed.xml)
```

| File | Role |
|------|------|
| `delta_model.py` | FK / IK / cloud / circle / helix |
| `model/delta_closed.xml` | MuJoCo closed-chain robot |
| `solve.py` | Task 4.1–4.3 plots |
| `animate_sim.py` | live GIFs |
