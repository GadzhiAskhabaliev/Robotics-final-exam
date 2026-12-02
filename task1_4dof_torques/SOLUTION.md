# Task 1 — solution

Method: lecture force propagation (tip → base).  
$J^{T}$ is then taken from the same formulas: $\tau = J^{T} f$ $\Rightarrow$ `tau.jacobian(force)` in SymPy.

Let $c_i=\cos q_i$, $s_i=\sin q_i$, $c_{34}=\cos(q_3+q_4)$, $s_{34}=\sin(q_3+q_4)$.

## DH

| i | $a_{i-1}$ | $\alpha_{i-1}$ | $d_i$ | $\theta_i$ |
|---|-----------|----------------|-------|------------|
| 1 | $0$ | $-\pi/2$ | $0$ | $q_1$ |
| 2 | $0$ | $\pi/2$ | $0$ | $q_2$ |
| 3 | $0$ | $-\pi/2$ | $L_1$ | $q_3$ |
| 4 | $0$ | $0$ | $0$ | $q_4$ |
| 5 (tool) | $L_2$ | $0$ | $0$ | $0$ |

## Torques

$$
\tau =
\begin{bmatrix}
\tau_1 \\
\tau_2 \\
\tau_3 \\
\tau_4
\end{bmatrix}
$$

$$
\tau_1 = \big( L_2 f_y\, s_2 + (L_1 f_x\, s_{34} + L_1 f_y\, c_{34} - L_2 f_z\, s_{34})\, c_2 \big) s_1 + (-L_1 f_x\, c_{34} + L_1 f_y\, s_{34} + L_2 f_z\, c_{34})\, c_1
$$

$$
\tau_2 = L_2 f_y\, c_2 - (L_1 f_x\, s_{34} + L_1 f_y\, c_{34} - L_2 f_z\, s_{34})\, s_2
$$

$$
\tau_3 = -L_1 f_x\, c_{34} + L_1 f_y\, s_{34} + L_2 f_z\, c_{34}
$$

$$
\tau_4 = L_2 f_y
$$

## Jacobian transpose (Task 1.2)

Tip moment is zero, so $f=(f_x,f_y,f_z)$ and $J^{T}$ is $4\times 3$: $\tau = J^{T} f$.  
Computed in code by `jacobian_transpose` = `tau.jacobian([fx,fy,fz])`.

**Row 1**

$$
\begin{bmatrix}
L_1(s_1 s_{34} c_2 - c_1 c_{34}) &
L_1 s_{34} c_1 + (L_1 c_2 c_{34} + L_2 s_2)\, s_1 &
L_2(-s_1 s_{34} c_2 + c_1 c_{34})
\end{bmatrix}
$$

**Row 2**

$$
\begin{bmatrix}
-L_1 s_2 s_{34} &
-L_1 s_2 c_{34} + L_2 c_2 &
L_2 s_2 s_{34}
\end{bmatrix}
$$

**Row 3**

$$
\begin{bmatrix}
-L_1 c_{34} &
L_1 s_{34} &
L_2 c_{34}
\end{bmatrix}
$$

**Row 4**

$$
\begin{bmatrix}
0 & L_2 & 0
\end{bmatrix}
$$

## Code

`dh.py` · `statics.py` (`force_propagation`, `jacobian_transpose`) · `solve.py`
