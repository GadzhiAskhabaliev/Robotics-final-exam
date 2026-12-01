# Task 3 — solution

3-wheel omni-robot: lecture IK/FK + trajectories with heading = path tangent.
Gazebo: closed-loop tracking on `/odom` → `/cmd_vel`.

## Lecture kinematics

Body twist $(V_x, V_y, \omega)$ → wheel linear speeds, then $\omega_i = v_i / R$:

$$
\begin{bmatrix} v_1 \\ v_2 \\ v_3 \end{bmatrix}
=
\begin{bmatrix}
\cos(\pi/6) & -\cos(\pi/3) & -l \\
0 & 1 & -l \\
-\cos(\pi/6) & -\cos(\pi/3) & -l
\end{bmatrix}
\begin{bmatrix} V_x \\ V_y \\ \omega \end{bmatrix}
$$

Lecture numbers: $R = 0.027$ m, $l = 0.1719$ m.

Check: $(V_x,V_y,\omega)=(1,0,0)$ → wheel rates $(32.075,\ 0,\ -32.075)$.

Forward kinematics = inverse of that map. World velocity = rotate body twist by robot yaw $\theta$.

## Trajectories

Heading always follows the path tangent.

| name | shape |
|------|--------|
| rectangle | unit square $[0,1]^2$ |
| circle | radius $2$, center $0$ |
| snake | $y = 0.5\sin(\pi x)$, $x\in[0,4]$ |

Offline plots: `frames/rectangle.png`, `circle.png`, `snake.png`.

## Gazebo results

Closed-loop carrot tracker (`gazebo_run.py`). Mean track error:

| trajectory | mean error |
|------------|------------|
| rectangle | $\approx 3.2$ cm |
| circle | $\approx 3.5$ cm |
| snake | $\approx 3.8$ cm |

Plots: `frames/gazebo_rectangle.png`, `gazebo_circle.png`, `gazebo_snake.png`.

## Code

- `omni_kinematics.py` — IK / FK
- `trajectories.py` — paths + offline plots
- `gazebo_run.py` / `run_gazebo.sh` — Gazebo tracking
