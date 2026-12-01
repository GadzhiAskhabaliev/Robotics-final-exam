# Task 1 — results (corrected DH)

Lecture method: force propagation tip → base.
Also includes Task 1.2: Jacobian transpose.
Open **on GitHub** so math renders.

## What was wrong before

Old DH had $\alpha_0 = 0$, so joint axes 1 and 2 were **parallel**.
That forced $\tau_1 \equiv \tau_2$. Fixed: $\alpha_0 = -\pi/2$ so the axes are perpendicular.

## DH table (modified / Craig)

| i | $a_{i-1}$ | $\alpha_{i-1}$ | $d_i$ | $\theta_i$ |
|---|-----------|----------------|-------|------------|
| 1 | $0$ | $- \pi / 2$ | $0$ | $q_{1}$ |
| 2 | $0$ | $\pi / 2$ | $0$ | $q_{2}$ |
| 3 | $0$ | $- \pi / 2$ | $L_{1}$ | $q_{3}$ |
| 4 | $0$ | $0$ | $0$ | $q_{4}$ |
| 5 (tool) | $L_{2}$ | $0$ | $0$ | $0$ |

## Joint torques (lecture propagation)

$$\tau = \begin{bmatrix}\tau_1\\ \tau_2\\ \tau_3\\ \tau_4\end{bmatrix}$$

$$\tau_1 = \left(L_{2} f_{y} \sin {q_{2}} + \left(L_{1} f_{x} \sin{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \cos{\left(q_{3} + q_{4} \right)} - L_{2} f_{z} \sin{\left(q_{3} + q_{4} \right)}\right) \cos {q_{2}}\right) \sin {q_{1}} + \left(- L_{1} f_{x} \cos{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \sin{\left(q_{3} + q_{4} \right)} + L_{2} f_{z} \cos{\left(q_{3} + q_{4} \right)}\right) \cos {q_{1}}$$

$$\tau_2 = L_{2} f_{y} \cos {q_{2}} - \left(L_{1} f_{x} \sin{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \cos{\left(q_{3} + q_{4} \right)} - L_{2} f_{z} \sin{\left(q_{3} + q_{4} \right)}\right) \sin {q_{2}}$$

$$\tau_3 = - L_{1} f_{x} \cos{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \sin{\left(q_{3} + q_{4} \right)} + L_{2} f_{z} \cos{\left(q_{3} + q_{4} \right)}$$

$$\tau_4 = L_{2} f_{y}$$

Sanity:

- $\tau_1 \neq \tau_2$
- $\tau_4 = L_2 f_y$ — only $L_2$ and $f_y$ (no $q_4$), because $^4R_5 = I$ and tip offset is along $x$

## Task 1.2 — Jacobian transpose $J^{T}$

$$
J^{T} = \left[\begin{matrix}- L_{1} \cos {q_{2}} - L_{2} \sin {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & - L_{1} \sin {q_{2}} \cos {q_{1}} - L_{2} \sin {q_{1}} \sin{\left(q_{3} + q_{4} \right)} + L_{2} \cos {q_{1}} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & 0 & 0 & 0 & 1\\L_{1} \sin {q_{1}} \sin {q_{2}} - L_{2} \left(\sin {q_{1}} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} + \sin{\left(q_{3} + q_{4} \right)} \cos {q_{1}}\right) & 0 & L_{1} \sin {q_{2}} \cos {q_{1}} + L_{2} \sin {q_{1}} \sin{\left(q_{3} + q_{4} \right)} - L_{2} \cos {q_{1}} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & 0 & 1 & 0\\- \left(L_{1} \cos {q_{2}} + L_{2} \sin {q_{2}} \cos{\left(q_{3} + q_{4} \right)}\right) \cos {q_{1}} & - L_{1} \sin {q_{2}} + L_{2} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & \left(L_{1} \cos {q_{2}} + L_{2} \sin {q_{2}} \cos{\left(q_{3} + q_{4} \right)}\right) \sin {q_{1}} & \sin {q_{1}} & 0 & \cos {q_{1}}\\- L_{2} \left(\sin {q_{1}} \cos{\left(q_{3} + q_{4} \right)} + \sin{\left(q_{3} + q_{4} \right)} \cos {q_{1}} \cos {q_{2}}\right) & - L_{2} \sin {q_{2}} \sin{\left(q_{3} + q_{4} \right)} & L_{2} \left(\sin {q_{1}} \sin{\left(q_{3} + q_{4} \right)} \cos {q_{2}} - \cos {q_{1}} \cos{\left(q_{3} + q_{4} \right)}\right) & - \sin {q_{2}} \cos {q_{1}} & \cos {q_{2}} & \sin {q_{1}} \sin {q_{2}}\end{matrix}\right]
$$

Same torques via $\tau = J^{T} F_0$. Difference vs propagation: **0**.

## Numeric check (demo pose only)

| | value |
|--|--|
| $q$ | $(0.2,\,-0.4,\,0.5,\,-0.25)$ |
| $L_1,L_2$ | $0.4,\,0.2$ |
| tip force | $(10,\,3,\,-5)$ |
| $\tau$ | $(-4.0643,\,1.4871,\,-4.5477,\,0.6000)$ |

## Code

- `dh.py` → `dh_rows()`
- `statics.py` → `force_propagation()` / `torques_via_jacobian()`
- `solve.py`
