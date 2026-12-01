# Task 3 — solution

3-wheel omni-robot: lecture IK/FK + trajectories with heading = path tangent.
Gazebo: closed-loop tracking on `/odom` → `/cmd_vel`.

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
