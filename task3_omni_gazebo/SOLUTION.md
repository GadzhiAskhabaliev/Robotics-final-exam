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

Forward kinematics = inverse of that map. World velocity = rotate body twist by robot yaw $\theta$.

## Offline preview (not Gazebo GUI)

GIFs below are a **top-down preview** of the same SDF body as in Gazebo (`gazebo/models/omni_robot`: blue disk + red nose), driven by the planned path.  
They are **not** screen recordings of `gzclient`.

### Rectangle

![rectangle animation](frames/rectangle.gif)

### Circle

![circle animation](frames/circle.gif)

### Snake

![snake animation](frames/snake.gif)

## Gazebo (real simulator run)

Live closed-loop tracking in Gazebo Classic + ROS 2:

```bash
bash run_gazebo.sh rectangle   # or circle | snake
```

What was logged from **`/odom` in Gazebo** (ref vs odom, mean track error):

| Trajectory | mean error | plot |
|------------|------------|------|
| rectangle | ~3.2 cm | `frames/gazebo_rectangle.png` |
| circle | ~3.5 cm | `frames/gazebo_circle.png` |
| snake | ~3.8 cm | `frames/gazebo_snake.png` |

![gazebo rectangle](frames/gazebo_rectangle.png)

![gazebo circle](frames/gazebo_circle.png)

![gazebo snake](frames/gazebo_snake.png)

Model: `gazebo/models/omni_robot/model.sdf` · world: `gazebo/worlds/omni.world` · controller: `gazebo_run.py`

## Code

- `omni_kinematics.py` — IK / FK
- `trajectories.py` — paths + offline preview GIFs
- `gazebo_run.py` / `run_gazebo.sh` — Gazebo closed-loop
