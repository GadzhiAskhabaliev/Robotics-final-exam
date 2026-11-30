# Task 2 — UR3 dynamic force analysis

Lecture: `Robotics_13_Manipulator_Dynamics_2026.pdf`  
Exam table: DH + masses + CoM; **inertia = 0**.

## Method (Newton–Euler)

**Outward** (base → tip): ω, ω̇, v̇, v̇_c, F = m v̇_c, N = 0 (I = 0)  
**Inward** (tip → base): f, n, τ_i = n_i · ẑ

State-space form from the lecture:

\[
\tau = M(\Theta)\ddot\Theta + V(\Theta,\dot\Theta) + G(\Theta)
\]

With I = 0 and often for the exam pose \(\dot q=\ddot q=0\) → only gravity \(G(q)\).

## Run

```bash
python3 solve.py
```
