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

## Numbers: $f=(100,\ 50,\ 10)$

Fast check at the straight pose $q_1=q_2=q_3=q_4=0$ (every $\cos=1$, every $\sin=0$):

$$
\tau_1 = -100\,L_1 + 10\,L_2
$$

$$
\tau_2 = 50\,L_2
$$

$$
\tau_3 = -100\,L_1 + 10\,L_2
$$

$$
\tau_4 = 50\,L_2
$$

$\tau_4 = L_2 f_y$ does not need the angles. Here $f_y=50$, so $\tau_4=50 L_2$ in any pose.

For the force vector (100, 50, 10) [уа́н ха́ндред, фи́фти, те́н] at the zero configuration where all angles are zero, our formulas simplify directly to these values: τ₁ [та́у уа́н] and τ₃ [та́у сри́] equal -100 L₁ + 10 L₂, while τ₂ [та́у ту́] and τ₄ [та́у фо́] equal 50 L₂—and τ₄ stays 50 L₂ in any robot pose.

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

Looking at the results, the torque on Joint 4 depends only on the last link because the tool is rigidly attached to it, while joints closer to the base carry the whole arm, so their loads depend on the link lengths and joint angles. Also, multiplying the 4-by-3 Jacobian transpose matrix by the tip force gives the exact same four motor loads.

## Code

`dh.py` · `statics.py` (`force_propagation`, `jacobian_transpose`) · `solve.py`
