# Task 1 — lecture result (force propagation)

Method from the lecture: walk the tip force back to the base, joint by joint.
Open this file **on GitHub** — formulas render as math.

## DH table

| i | $a_{i-1}$ | $\alpha_{i-1}$ | $d_i$ | $\theta_i$ |
|---|-----------|----------------|-------|------------|
| 1 | $0$ | $0$ | $0$ | $q_{1}$ |
| 2 | $0$ | $- \pi / 2$ | $0$ | $q_{2}$ |
| 3 | $0$ | $\pi / 2$ | $L_{1}$ | $q_{3}$ |
| 4 | $0$ | $- \pi / 2$ | $0$ | $q_{4}$ |
| 5 (tool) | $0$ | $0$ | $L_{2}$ | $0$ |

## Joint torques (answer)

$$\tau = \begin{bmatrix}\tau_1\\ \tau_2\\ \tau_3\\ \tau_4\end{bmatrix}$$

$$\tau_1 = - L_{2} \left(f_{x} \cos {q_{4}} - f_{y} \sin {q_{4}}\right) \cos {q_{2}} + \left(L_{1} \left(f_{z} \cos {q_{3}} + \left(f_{x} \cos {q_{4}} - f_{y} \sin {q_{4}}\right) \sin {q_{3}}\right) + L_{2} \left(f_{x} \sin {q_{4}} + f_{y} \cos {q_{4}}\right) \cos {q_{3}}\right) \sin {q_{2}}$$

$$\tau_2 = - L_{2} \left(f_{x} \cos {q_{4}} - f_{y} \sin {q_{4}}\right) \cos {q_{2}} + \left(L_{1} \left(f_{z} \cos {q_{3}} + \left(f_{x} \cos {q_{4}} - f_{y} \sin {q_{4}}\right) \sin {q_{3}}\right) + L_{2} \left(f_{x} \sin {q_{4}} + f_{y} \cos {q_{4}}\right) \cos {q_{3}}\right) \sin {q_{2}}$$

$$\tau_3 = - L_{1} \left(f_{z} \sin {q_{3}} - \left(f_{x} \cos {q_{4}} - f_{y} \sin {q_{4}}\right) \cos {q_{3}}\right) - L_{2} \left(f_{x} \sin {q_{4}} + f_{y} \cos {q_{4}}\right) \sin {q_{3}}$$

$$\tau_4 = L_{2} \left(- f_{x} \cos {q_{4}} + f_{y} \sin {q_{4}}\right)$$

## Numeric check (demo pose only)

Not from the exam sheet — only shows the code runs.

| | value |
|--|--|
| $q$ | $(0.2,\,-0.4,\,0.5,\,-0.25)$ |
| $L_1,L_2$ | $0.4,\,0.2$ |
| tip force | $(10,\,0,\,-5)$ |
| $\tau$ | $(-1.6558,\,-1.6558,\,4.5973,\,-1.9378)$ |

## Code

- `dh.py` → `dh_rows()`
- `statics.py` → `force_propagation()`
- `solve.py`
