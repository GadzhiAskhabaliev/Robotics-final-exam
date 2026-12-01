# Task 1 — solution

Method: lecture force propagation (tip → base).

## DH

| i | $a_{i-1}$ | $\alpha_{i-1}$ | $d_i$ | $\theta_i$ |
|---|-----------|----------------|-------|------------|
| 1 | $0$ | $- \pi / 2$ | $0$ | $q_{1}$ |
| 2 | $0$ | $\pi / 2$ | $0$ | $q_{2}$ |
| 3 | $0$ | $- \pi / 2$ | $L_{1}$ | $q_{3}$ |
| 4 | $0$ | $0$ | $0$ | $q_{4}$ |
| 5 (tool) | $L_{2}$ | $0$ | $0$ | $0$ |

## Torques

$$\tau=\begin{bmatrix}\tau_1\\\tau_2\\\tau_3\\\tau_4\end{bmatrix}$$

$$\tau_1=\left(L_{2} f_{y} \sin {q_{2}} + \left(L_{1} f_{x} \sin{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \cos{\left(q_{3} + q_{4} \right)} - L_{2} f_{z} \sin{\left(q_{3} + q_{4} \right)}\right) \cos {q_{2}}\right) \sin {q_{1}} + \left(- L_{1} f_{x} \cos{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \sin{\left(q_{3} + q_{4} \right)} + L_{2} f_{z} \cos{\left(q_{3} + q_{4} \right)}\right) \cos {q_{1}}$$

$$\tau_2=L_{2} f_{y} \cos {q_{2}} - \left(L_{1} f_{x} \sin{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \cos{\left(q_{3} + q_{4} \right)} - L_{2} f_{z} \sin{\left(q_{3} + q_{4} \right)}\right) \sin {q_{2}}$$

$$\tau_3=- L_{1} f_{x} \cos{\left(q_{3} + q_{4} \right)} + L_{1} f_{y} \sin{\left(q_{3} + q_{4} \right)} + L_{2} f_{z} \cos{\left(q_{3} + q_{4} \right)}$$

$$\tau_4=L_{2} f_{y}$$

## Jacobian transpose (Task 1.2)

$$
J^{T}=\left[\begin{matrix}- L_{1} \cos {q_{2}} - L_{2} \sin {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & - L_{1} \sin {q_{2}} \cos {q_{1}} - L_{2} \sin {q_{1}} \sin{\left(q_{3} + q_{4} \right)} + L_{2} \cos {q_{1}} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & 0 & 0 & 0 & 1\\L_{1} \sin {q_{1}} \sin {q_{2}} - L_{2} \left(\sin {q_{1}} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} + \sin{\left(q_{3} + q_{4} \right)} \cos {q_{1}}\right) & 0 & L_{1} \sin {q_{2}} \cos {q_{1}} + L_{2} \sin {q_{1}} \sin{\left(q_{3} + q_{4} \right)} - L_{2} \cos {q_{1}} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & 0 & 1 & 0\\- \left(L_{1} \cos {q_{2}} + L_{2} \sin {q_{2}} \cos{\left(q_{3} + q_{4} \right)}\right) \cos {q_{1}} & - L_{1} \sin {q_{2}} + L_{2} \cos {q_{2}} \cos{\left(q_{3} + q_{4} \right)} & \left(L_{1} \cos {q_{2}} + L_{2} \sin {q_{2}} \cos{\left(q_{3} + q_{4} \right)}\right) \sin {q_{1}} & \sin {q_{1}} & 0 & \cos {q_{1}}\\- L_{2} \left(\sin {q_{1}} \cos{\left(q_{3} + q_{4} \right)} + \sin{\left(q_{3} + q_{4} \right)} \cos {q_{1}} \cos {q_{2}}\right) & - L_{2} \sin {q_{2}} \sin{\left(q_{3} + q_{4} \right)} & L_{2} \left(\sin {q_{1}} \sin{\left(q_{3} + q_{4} \right)} \cos {q_{2}} - \cos {q_{1}} \cos{\left(q_{3} + q_{4} \right)}\right) & - \sin {q_{2}} \cos {q_{1}} & \cos {q_{2}} & \sin {q_{1}} \sin {q_{2}}\end{matrix}\right]
$$

## Code

`dh.py`, `statics.py` (`force_propagation`), `solve.py`
