# Task 3 — solution

3-wheel omni-robot: lecture IK/FK + trajectories with heading = path tangent.
**Animate the motion** (GIFs below + Gazebo live run).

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

## Animations

Blue triangle = robot; tip = heading (path tangent). Green = trail.

### Rectangle

![rectangle animation](frames/rectangle.gif)

### Circle

![circle animation](frames/circle.gif)

### Snake

![snake animation](frames/snake.gif)

## Gazebo

Live animation in simulator:

```bash
bash run_gazebo.sh rectangle   # or circle | snake
```

Closed-loop tracking mean error ≈ 3.2 / 3.5 / 3.8 cm.  
Result plots: `frames/gazebo_rectangle.png`, `gazebo_circle.png`, `gazebo_snake.png`.

## Code

- `omni_kinematics.py` — IK / FK
- `trajectories.py` — paths, PNG + **GIF animation**
- `gazebo_run.py` / `run_gazebo.sh` — Gazebo motion
