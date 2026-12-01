# Task 2 — solution

Method: lecture Newton–Euler (outward → inward). Exam table: inertia $I=0$, so rotational $N_i=0$.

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
\tau_1 = -15.1267
$$

$$
\tau_2 = 0.7204
$$

$$
\tau_3 = 2.3847
$$

$$
\tau_4 = 0
$$

$$
\tau_5 = 0
$$

$$
\tau_6 = 0
$$

Or as one vector:

$$
\tau = (-15.1267,\ 0.7204,\ 2.3847,\ 0,\ 0,\ 0)^{\top}
$$

## Code

`ur3_params.py` · `newton_euler.py` · `solve.py`
