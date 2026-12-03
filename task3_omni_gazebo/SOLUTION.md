# Task 3 — solution

3-wheel omni-robot: lecture IK/FK + trajectories with heading = path tangent.

## Lecture kinematics

Body twist $(V_x, V_y, \omega)$ → wheel linear speeds $v_1,v_2,v_3$, then $\omega_i = v_i / R$.

$$
v = J\,u,\qquad u=(V_x,\ V_y,\ \omega)^{\top},\qquad v=(v_1,\ v_2,\ v_3)^{\top}
$$

Lecture matrix $J$ (rows = wheels):

$$
\text{row }1:\ (\cos(\pi/6),\ -\cos(\pi/3),\ -l)
$$

$$
\text{row }2:\ (0,\ 1,\ -l)
$$

$$
\text{row }3:\ (-\cos(\pi/6),\ -\cos(\pi/3),\ -l)
$$

Lecture numbers: $R = 0.027$ m, $l = 0.1719$ m.

Check: $(V_x, V_y, \omega)=(1,\ 0,\ 0)$ → wheel rates $(32.075,\ 0,\ -32.075)$.

## Gazebo (real simulator)

Closed-loop in **Gazebo Classic + ROS 2 Humble**: `/odom` → controller → `/cmd_vel`.  
Model: `gazebo/models/omni_robot` (blue disk + red nose).

### Live GUI recordings

All in folder [`gazebo_gifs/`](gazebo_gifs/).

#### Circle (mean track err ≈ 3.2 cm)

![gazebo circle live](gazebo_gifs/gazebo_circle_live.gif)

#### Rectangle (mean track err ≈ 2.6 cm)

![gazebo rectangle live](gazebo_gifs/gazebo_rectangle_live.gif)

#### Snake (mean track err ≈ 3.7 cm)

![gazebo snake live](gazebo_gifs/gazebo_snake_live.gif)

### Odometry vs reference (from same runs)

![gazebo circle plot](frames/gazebo_circle.png)

![gazebo rectangle plot](frames/gazebo_rectangle.png)

![gazebo snake plot](frames/gazebo_snake.png)

```bash
bash run_gazebo.sh rectangle   # or circle | snake
```

## Offline path preview (optional)

Not Gazebo — top-down matplotlib of the planned path: `frames/circle.gif`, `rectangle.gif`, `snake.gif`.

## Code

- `omni_kinematics.py` — IK / FK
- `trajectories.py` — paths + offline preview
- `gazebo_run.py` / `run_gazebo.sh` — Gazebo closed-loop
