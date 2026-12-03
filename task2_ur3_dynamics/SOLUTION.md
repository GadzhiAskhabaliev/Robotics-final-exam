# Task 2 — solution

Method: lecture Newton–Euler (outward → inward).
Exam table uses **Standard DH** columns $(a,d,\alpha)$; inertia $I=0$ so $N_i=0$.

Lecture form: $\tau = M(q)\ddot{q} + V(q,\dot{q}) + G(q)$.
With $\dot{q}=\ddot{q}=0$ and $I=0$ → only gravity: $\tau = G(q)$.

## Parameters (exam table)

| joint | $a$ [m] | $d$ [m] | $\alpha$ [rad] | mass [kg] | CoM $(x,y,z)$ [m] | $I$ |
|------:|--------:|--------:|----------------|---------:|-------------------|-----|
| 1 | $0$ | $0.1519$ | $\pi/2$ | $2.00$ | $(0,\ -0.02,\ 0)$ | $0$ |
| 2 | $-0.24365$ | $0$ | $0$ | $3.42$ | $(0.13,\ 0,\ 0.1157)$ | $0$ |
| 3 | $-0.21325$ | $0$ | $0$ | $1.26$ | $(0.05,\ 0,\ 0.0238)$ | $0$ |
| 4 | $0$ | $0.11235$ | $\pi/2$ | $0.80$ | $(0,\ 0,\ 0.01)$ | $0$ |
| 5 | $0$ | $0.08535$ | $-\pi/2$ | $0.80$ | $(0,\ 0,\ 0.01)$ | $0$ |
| 6 | $0$ | $0.0819$ | $0$ | $0.35$ | $(0,\ 0,\ -0.02)$ | $0$ |

Gravity in base: $g = (0, 0, -9.81)\ \mathrm{m/s}^2$.

## Algorithm (lecture)

1. **Outward** (base → tip): angular velocity/acceleration, linear acceleration, CoM acceleration, $F_i = m_i \dot{v}_{c,i}$, $N_i=0$.
2. **Inward** (tip → base): force/moment recursion, $\tau_i = n_i \cdot \hat{z}$.

## Result

Demo configuration (radians):

$$
q = (0,\ -\pi/4,\ \pi/3,\ -\pi/2,\ \pi/2,\ 0)
$$

Static gravity torques $\tau = G(q)$ [N·m]:

$$
\tau_1 = 0
$$

$$
\tau_2 = -15.0922
$$

$$
\tau_3 = -6.9707
$$

$$
\tau_4 = -1.0812
$$

$$
\tau_5 = 0
$$

$$
\tau_6 = 0
$$

Or as one vector:

$$
\tau = (0,\ -15.0922,\ -6.9707,\ -1.0812,\ 0,\ 0)^{\top}
$$

Why $\tau_1 = 0$: joint 1 rotates about vertical $z_0$ (parallel to gravity), so gravity makes no torque on the base joint.

## Visualization

Real UR3 mesh (MuJoCo) moves from home \(q=0\) to the demo pose above:

![ur3 pose](frames/ur3_to_demo_pose.gif)

Still: `frames/ur3_demo_pose.png` · model: `model/scene.xml` (UR meshes).

Needs: `mujoco`, `imageio`, `Pillow`.

```bash
python3 solve.py
python3 animate_pose.py
```

## Code

`ur3_params.py` · `newton_euler.py` (Standard DH) · `solve.py` · `animate_pose.py` · `model/`
