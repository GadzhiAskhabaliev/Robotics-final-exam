# Task 1 — 4-DoF joint torques

From the exam slide + lecture **Robotics_13 Static Forces / Jacobian**.

## Goal

Given tip force in frame 5 and zero tip moment:

\[
{}^{5}F=\begin{bmatrix}f_x\\f_y\\f_z\end{bmatrix},\quad
{}^{5}N=0
\quad\Rightarrow\quad
\tau=\begin{bmatrix}\tau_1&\tau_2&\tau_3&\tau_4\end{bmatrix}^{T}
\]

## Lecture formulas we use

Force propagation (tip → base):

\[
{}^{i}f_i={}^{i}_{i+1}R\,{}^{i+1}f_{i+1}
\]
\[
{}^{i}n_i={}^{i}_{i+1}R\,{}^{i+1}n_{i+1}+{}^{i}P_{i+1}\times{}^{i}f_i
\]
\[
\tau_i={}^{i}n_i\cdot\hat{z}
\]

Jacobian form (same answer):

\[
\tau=J^{T}F
\]

## Run

```bash
python3 solve.py
```

## Files

| File | Role |
|------|------|
| `dh.py` | modified DH + transforms |
| `statics.py` | force propagation + `JᵀF` |
| `solve.py` | prints DH, `Jᵀ`, both τ |
| `Robotics_13_Static_Forces_Jacobian_2026.pdf` | lecture |
| `lecture_p21.png` | exam task figure |

## Defense result (no live run)

Open [`results_lecture.md`](results_lecture.md) — corrected DH, lecture torques, and $J^{T}$ with rendered math.

Note: an earlier DH had $\alpha_0=0$ (parallel axes 1–2 → $\tau_1=\tau_2$). That is fixed in `dh.py`.
