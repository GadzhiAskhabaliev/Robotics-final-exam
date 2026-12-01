# Task 1 — solution

Method: lecture force propagation (tip → base).

Let $s_i=\sin q_i$, $c_i=\cos q_i$, $q_{34}=q_3+q_4$, $s_{34}=\sin q_{34}$, $c_{34}=\cos q_{34}$.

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
\tau=\begin{bmatrix}\tau_1\\ \tau_2\\ \tau_3\\ \tau_4\end{bmatrix}
$$

$$
\begin{aligned}
\tau_1
&= \Big( L_2 f_y\, s_2
+ \big( L_1 f_x\, s_{34} + L_1 f_y\, c_{34} - L_2 f_z\, s_{34} \big) c_2 \Big) s_1 \\
&\quad + \big( -L_1 f_x\, c_{34} + L_1 f_y\, s_{34} + L_2 f_z\, c_{34} \big) c_1
\end{aligned}
$$

$$
\begin{aligned}
\tau_2
&= L_2 f_y\, c_2
- \big( L_1 f_x\, s_{34} + L_1 f_y\, c_{34} - L_2 f_z\, s_{34} \big) s_2
\end{aligned}
$$

$$
\tau_3 = -L_1 f_x\, c_{34} + L_1 f_y\, s_{34} + L_2 f_z\, c_{34}
$$

$$
\tau_4 = L_2 f_y
$$

## Jacobian transpose (Task 1.2)

$J^T$ is $4\times 6$. Rows below (each row goes down the page):

**Row 1**

$$
\begin{aligned}
&\big[-L_1 c_2 - L_2 s_2 c_{34}, \\
&\quad -L_1 s_2 c_1 - L_2 s_1 s_{34} + L_2 c_1 c_2 c_{34}, \\
&\quad 0,\ 0,\ 0,\ 1\big]
\end{aligned}
$$

**Row 2**

$$
\begin{aligned}
&\big[L_1 s_1 s_2 - L_2(s_1 c_2 c_{34} + s_{34} c_1), \\
&\quad 0, \\
&\quad L_1 s_2 c_1 + L_2 s_1 s_{34} - L_2 c_1 c_2 c_{34}, \\
&\quad 0,\ 1,\ 0\big]
\end{aligned}
$$

**Row 3**

$$
\begin{aligned}
&\big[-(L_1 c_2 + L_2 s_2 c_{34}) c_1, \\
&\quad -L_1 s_2 + L_2 c_2 c_{34}, \\
&\quad (L_1 c_2 + L_2 s_2 c_{34}) s_1, \\
&\quad s_1,\ 0,\ c_1\big]
\end{aligned}
$$

**Row 4**

$$
\begin{aligned}
&\big[-L_2(s_1 c_{34} + s_{34} c_1 c_2), \\
&\quad -L_2 s_2 s_{34}, \\
&\quad L_2(s_1 s_{34} c_2 - c_1 c_{34}), \\
&\quad -s_2 c_1,\ c_2,\ s_1 s_2\big]
\end{aligned}
$$

## Code

`dh.py` · `statics.py` (`force_propagation`) · `solve.py`
