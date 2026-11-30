#!/usr/bin/env python3
"""Fill TODOs in graph_slam_lecture_todo_1.ipynb and append Part 5 solutions."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
NB_PATH = ROOT / "graph_slam_lecture_todo_1.ipynb"

CELL3 = r'''import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Polygon as MplPolygon
from matplotlib.animation import FuncAnimation
from IPython.display import HTML
from scipy.cluster.hierarchy import linkage, fcluster
from scipy import ndimage
import heapq, math, time

rng = np.random.default_rng(10)
plt.rcParams.update({"figure.dpi": 110, "axes.grid": True, "grid.alpha": 0.25})

# SE(2) toolbox
def wrap(a):
    """Map angle(s) to [-pi, pi): (a+pi) mod 2pi, then shift back by pi."""
    return (a + np.pi) % (2 * np.pi) - np.pi

def R2(theta):
    """2x2 rotation matrix [[cos,-sin],[sin,cos]]; rotates column vectors by theta."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])

def relative_pose(xi, xj):
    """Pose of j expressed in i's local frame."""
    d = xj[:2] - xi[:2]
    t = R2(xi[2]).T @ d
    return np.array([t[0], t[1], wrap(xj[2] - xi[2])])

def compose(xi, z):
    """Apply local motion z to pose xi."""
    xy = xi[:2] + R2(xi[2]) @ z[:2]
    return np.array([xy[0], xy[1], wrap(xi[2] + z[2])])

def pose_slice(i):
    """Indices of pose i in the state vector: 3 numbers (x, y, theta)."""
    return slice(3 * i, 3 * i + 3)                 # poses occupy the first 3N entries

def lm_slice(N, k):
    """Indices of landmark k: 2 numbers (x, y), stored after all N poses."""
    return slice(3 * N + 2 * k, 3 * N + 2 * k + 2) # landmarks start at index 3N

# ---- round-trip sanity check: compose then relative must return the motion ----
xi = np.array([1.0, 2.0, 0.7])                     # arbitrary pose
z = np.array([0.5, -0.2, 0.1])                     # arbitrary local motion
xj = compose(xi, z)                                # move
z_back = relative_pose(xi, xj)                     # measure the motion back
print("compose/relative pose error:", np.abs(z_back - z).max())   # expect ~0
print("toolbox ready: state = [poses (3 each); landmarks (2 each)]")
'''

CELL10 = r'''# noise levels and information matrices
sig_odom_t, sig_odom_th = 0.02, 0.01     # odometry std: translation [m], rotation [rad]
sig_rng, sig_brg = 0.05, 0.02            # landmark sensor std: range [m], bearing [rad]
Omega_pp = np.diag([1 / sig_odom_t**2, 1 / sig_odom_t**2, 1 / sig_odom_th**2])  # pose-pose trust
Omega_pl = np.diag([1 / sig_rng**2, 1 / sig_brg**2])                            # pose-landmark trust

# ---------------- simulate the three factor types ----------------
edges_odom, edges_loop, edges_pl = [], [], []    # each edge = (i, j, measurement, Omega)

# pose-pose factor: consecutive odometry
for i in range(N - 1):
    z_true = relative_pose(poses_gt[i], poses_gt[i + 1])
    z = z_true + rng.normal(0.0, [sig_odom_t, sig_odom_t, sig_odom_th])
    z[2] = wrap(z[2])
    edges_odom.append((i, i + 1, z, Omega_pp.copy()))

# long-baseline loop-closure candidates: non-adjacent poses that revisit nearby space
for i in range(N):
    for j in range(i + 12, N):
        if np.linalg.norm(poses_gt[i, :2] - poses_gt[j, :2]) < 2.5:
            z_true = relative_pose(poses_gt[i], poses_gt[j])
            z = z_true + rng.normal(0.0, [sig_odom_t, sig_odom_t, sig_odom_th])
            z[2] = wrap(z[2])
            edges_loop.append((i, j, z, Omega_pp.copy()))

# "end meets start" closure
z_true = relative_pose(poses_gt[N - 1], poses_gt[0])
z = z_true + rng.normal(0.0, [sig_odom_t, sig_odom_t, sig_odom_th])
z[2] = wrap(z[2])
edges_loop.append((N - 1, 0, z, Omega_pp.copy()))

# pose-landmark factors (range-bearing)
R_MAX, MAX_OBS = 9.5, 10
for i in range(N):
    xi = poses_gt[i]
    cands = []
    for k in range(M):
        d_body = R2(xi[2]).T @ (lms_gt[k] - xi[:2])
        r = float(np.linalg.norm(d_body))
        if 1e-6 < r <= R_MAX:
            brg = float(np.arctan2(d_body[1], d_body[0]))
            cands.append((r, k, brg))
    cands.sort(key=lambda t: t[0])
    for r, k, brg in cands[:MAX_OBS]:
        z = np.array([r, brg]) + rng.normal(0.0, [sig_rng, sig_brg])
        z[1] = wrap(z[1])
        edges_pl.append((i, k, z, Omega_pl.copy()))

# guarantee at least one observation per landmark
seen = set(k for _, k, _, _ in edges_pl)
n_forced = 0
for k in range(M):
    if k not in seen:
        i = int(np.argmin(np.linalg.norm(poses_gt[:, :2] - lms_gt[k], axis=1)))
        d_body = R2(poses_gt[i, 2]).T @ (lms_gt[k] - poses_gt[i, :2])
        r = float(np.linalg.norm(d_body))
        brg = float(np.arctan2(d_body[1], d_body[0]))
        z = np.array([r, brg]) + rng.normal(0.0, [sig_rng, sig_brg])
        z[1] = wrap(z[1])
        edges_pl.append((i, k, z, Omega_pl.copy()))
        n_forced += 1

print(f"world: {N} poses, {M} landmarks on {len(BLOBS_GT)} blobs")
print(f"edges: {len(edges_odom)} odometry, {len(edges_loop)} loop-closure, {len(edges_pl)} landmark observations")
print(f"landmarks needing a forced first observation: {n_forced} (else H would be singular)")
'''

CELL12 = r'''# residuals

def res_pp(xi, xj, z):
    """Pose-pose residual: predicted relative pose minus measured one."""
    e = relative_pose(xi, xj) - z
    e[2] = wrap(e[2])
    return e

def res_pl(xi, m, z):
    """Pose-landmark residual: [range error, bearing error]."""
    d = R2(xi[2]).T @ (m - xi[:2])
    r = np.linalg.norm(d)
    brg = np.arctan2(d[1], d[0])
    return np.array([r - z[0], wrap(brg - z[1])])


# Jacobians
SKEW = np.array([[0.0, -1.0], [1.0, 0.0]])       # S: rotates a vector by +90 degrees
def jac_pp(xi, xj):
    """Analytic pose-pose Jacobian blocks."""
    dt = xj[:2] - xi[:2]
    RiT = R2(xi[2]).T
    Ji = np.zeros((3, 3))
    Jj = np.zeros((3, 3))
    Ji[:2, :2] = -RiT
    Ji[:2, 2] = -RiT @ (SKEW @ dt)   # d(R^T Δ)/dθi
    Ji[2, 2] = -1.0
    Jj[:2, :2] = RiT
    Jj[2, 2] = 1.0
    return Ji, Jj

def jac_pl(xi, m):
    """Analytic pose-landmark Jacobian blocks."""
    dx, dy = (m - xi[:2])
    r2 = dx * dx + dy * dy
    r = np.sqrt(r2)
    Jp = np.zeros((2, 3))
    Jm = np.zeros((2, 2))
    # range row
    Jp[0, 0] = -dx / r
    Jp[0, 1] = -dy / r
    Jp[0, 2] = 0.0
    Jm[0, 0] = dx / r
    Jm[0, 1] = dy / r
    # bearing row (world atan2 - theta)
    Jp[1, 0] = dy / r2
    Jp[1, 1] = -dx / r2
    Jp[1, 2] = -1.0
    Jm[1, 0] = -dy / r2
    Jm[1, 1] = dx / r2
    return Jp, Jm

# objective
def compute_cost(x, N, M, epp, epl):
    """Total weighted squared error F(x) = 1/2 sum e^T Omega e over all factors."""
    F = 0.0
    for i, j, z, Om in epp:
        e = res_pp(x[pose_slice(i)], x[pose_slice(j)], z)
        F += 0.5 * float(e @ Om @ e)
    for i, k, z, Om in epl:
        e = res_pl(x[pose_slice(i)], x[lm_slice(N, k)], z)
        F += 0.5 * float(e @ Om @ e)
    return F

# linearization
def linearize(x, N, M, epp, epl):
    """Accumulate H = sum J^T Omega J and b = sum J^T Omega e (the normal equations)."""
    D = 3 * N + 2 * M
    H = np.zeros((D, D)); b = np.zeros(D)
    for i, j, z, Om in epp:
        xi, xj = x[pose_slice(i)], x[pose_slice(j)]
        e = res_pp(xi, xj, z)
        Ji, Jj = jac_pp(xi, xj)
        si, sj = pose_slice(i), pose_slice(j)
        H[si, si] += Ji.T @ Om @ Ji
        H[si, sj] += Ji.T @ Om @ Jj
        H[sj, si] += Jj.T @ Om @ Ji
        H[sj, sj] += Jj.T @ Om @ Jj
        b[si] += Ji.T @ Om @ e
        b[sj] += Jj.T @ Om @ e
    for i, k, z, Om in epl:
        xi, mk = x[pose_slice(i)], x[lm_slice(N, k)]
        e = res_pl(xi, mk, z)
        Jp, Jm = jac_pl(xi, mk)
        si, sk = pose_slice(i), lm_slice(N, k)
        H[si, si] += Jp.T @ Om @ Jp
        H[si, sk] += Jp.T @ Om @ Jm
        H[sk, si] += Jm.T @ Om @ Jp
        H[sk, sk] += Jm.T @ Om @ Jm
        b[si] += Jp.T @ Om @ e
        b[sk] += Jm.T @ Om @ e
    return H, b

# ---- trust check: analytic Jacobians vs central finite differences ----
x_test = np.concatenate([poses_gt.ravel(), lms_gt.ravel()]) + rng.normal(0, 0.1, 3 * N + 2 * M)
eps, err = 1e-6, 0.0
for (i, j, z, _) in edges_odom[:5]:
    xi, xj = x_test[pose_slice(i)].copy(), x_test[pose_slice(j)].copy()
    Ji, Jj = jac_pp(xi, xj)
    for col in range(3):
        d = np.zeros(3); d[col] = eps
        err = max(err, np.abs((res_pp(xi + d, xj, z) - res_pp(xi - d, xj, z)) / (2 * eps) - Ji[:, col]).max())
        err = max(err, np.abs((res_pp(xi, xj + d, z) - res_pp(xi, xj - d, z)) / (2 * eps) - Jj[:, col]).max())
for (i, k, z, _) in edges_pl[:5]:
    xi, m = x_test[pose_slice(i)].copy(), x_test[lm_slice(N, k)].copy()
    Jp, Jm = jac_pl(xi, m)
    for col in range(3):
        d = np.zeros(3); d[col] = eps
        err = max(err, np.abs((res_pl(xi + d, m, z) - res_pl(xi - d, m, z)) / (2 * eps) - Jp[:, col]).max())
    for col in range(2):
        d = np.zeros(2); d[col] = eps
        err = max(err, np.abs((res_pl(xi, m + d, z) - res_pl(xi, m - d, z)) / (2 * eps) - Jm[:, col]).max())
print(f"max |analytic J - finite-difference J| = {err:.2e}   (should be ~0)")
'''

CELL14 = r'''# the LM solver
def boxplus(x, dx, N):
    """Add update then wrap every yaw."""
    out = x + dx
    for i in range(N):
        out[3 * i + 2] = wrap(out[3 * i + 2])
    return out

def solve_lm(x0, N, M, epp, epl, max_iters=40, lam=1e-3, w_prior=1e6, prior0=None, verbose=False):
    """Levenberg-Marquardt on the factor graph. Returns (state, cost history, final H)."""
    prior0 = np.zeros(3) if prior0 is None else prior0
    x = x0.copy()
    cost = compute_cost(x, N, M, epp, epl)
    hist = [cost]
    H = np.eye(3 * N + 2 * M)
    for it in range(max_iters):
        H, b = linearize(x, N, M, epp, epl)
        # gauge prior on pose 0
        s0 = pose_slice(0)
        H[s0, s0] += w_prior * np.eye(3)
        e0 = x[s0] - prior0
        e0[2] = wrap(e0[2])
        b[s0] += w_prior * e0

        diagH = np.diag(H).copy()
        diagH[diagH < 1e-12] = 1e-12
        A = H + lam * np.diag(diagH)
        try:
            dx = np.linalg.solve(A, -b)
        except np.linalg.LinAlgError:
            lam = min(10 * lam, 1e8)
            hist.append(cost)
            continue

        x_trial = boxplus(x, dx, N)
        cost_trial = compute_cost(x_trial, N, M, epp, epl)
        if cost_trial < cost:
            dF = cost - cost_trial
            x, cost = x_trial, cost_trial
            hist.append(cost)
            lam = max(lam / 2, 1e-8)
            if verbose:
                print(f"  it {it:02d} ACCEPT  F={cost:.4e}  ||dx||={np.linalg.norm(dx):.2e}  lam={lam:.1e}")
            if np.linalg.norm(dx) < 1e-6 or dF < 1e-9:
                break
        else:
            lam = min(10 * lam, 1e8)
            hist.append(cost)
            if verbose:
                print(f"  it {it:02d} REJECT  F={cost:.4e}  lam->{lam:.1e}")
    return x, hist, H

# ---- from obs, initial guess: integrate noisy odometry (drift!), back-project landmarks ----
def initial_guess(N, M, edges_odom, edges_pl, prior0):
    pe = np.zeros((N, 3))
    pe[0] = prior0
    for i in range(N - 1):
        z = edges_odom[i][2] + rng.normal(0, [0.05, 0.05, 0.02])
        pe[i + 1] = compose(pe[i], z)
    le = np.full((M, 2), np.nan); seen = np.zeros(M, bool)
    for i, k, z, _ in edges_pl:
        if not seen[k]:
            le[k] = pe[i, :2] + R2(pe[i, 2]) @ np.array([z[0] * np.cos(z[1]), z[0] * np.sin(z[1])])
            le[k] += rng.normal(0, 0.2, 2); seen[k] = True
    le[~seen] = rng.normal(0, 1.0, (~seen).sum() * 2).reshape(-1, 2)
    return np.concatenate([pe.ravel(), le.ravel()])

def metrics(x, N, M):
    """ATE = root-mean-square pose position error; lm RMSE = landmark position error."""
    pe = x[:3 * N].reshape(N, 3); le = x[3 * N:].reshape(M, 2)
    ate = np.sqrt(np.mean(np.sum((pe[:, :2] - poses_gt[:, :2]) ** 2, 1)))
    lme = np.sqrt(np.mean(np.sum((le - lms_gt) ** 2, 1)))
    return ate, lme

x_init = initial_guess(N, M, edges_odom, edges_pl, X_PRIOR0)
t0 = time.time()
x_noLC, hist_noLC, H_noLC = solve_lm(x_init, N, M, edges_odom, edges_pl, prior0=X_PRIOR0)
print(f"solved (odometry+landmarks only) in {time.time()-t0:.2f}s, {len(hist_noLC)} iterations")
ate0, lme0 = metrics(x_init, N, M)
ate1, lme1 = metrics(x_noLC, N, M)
print(f"ATE  init {ate0:.3f} m -> optimized {ate1:.3f} m")
print(f"landmark RMSE  init {lme0:.3f} m -> optimized {lme1:.3f} m")
'''

CELL17 = r'''# add loop edges and re-solve
t0 = time.time()
epp_all = edges_odom + edges_loop
x_opt, hist_opt, H_opt = solve_lm(x_init, N, M, epp_all, edges_pl, prior0=X_PRIOR0)
print(f"solved with loop closures in {time.time()-t0:.2f}s")
ate2, lme2 = metrics(x_opt, N, M)
print(f"{'':22s} {'ATE [m]':>9s} {'lm RMSE [m]':>12s}")
print(f"{'initial':22s} {ate0:9.3f} {lme0:12.3f}")
print(f"{'no loop closure':22s} {ate1:9.3f} {lme1:12.3f}")
print(f"{'with loop closure':22s} {ate2:9.3f} {lme2:12.3f}")

fig, axes = plt.subplots(1, 3, figsize=(15, 5))
plot_solution(x_noLC, "no loop closure", axes[0])
plot_solution(x_opt, "with loop closure", axes[1])
axes[2].semilogy(hist_noLC, "o-", label="no LC")
axes[2].semilogy(hist_opt, "s-", label="with LC")
axes[2].legend(); axes[2].set_title("LM cost"); axes[2].set_xlabel("iteration")
plt.tight_layout(); plt.show()
print("Check: ATE and lm RMSE drop more.")
'''

PART5_MD = """# Part 5 — Exam Tasks (solutions)

**1. Custom graph** — denser loop closures (any pair within 3 m and |i−j|≥6) **plus** landmark–landmark ring edges on the same blob.

**2. Bearing-only** — drop range; residual is bearing only; landmarks initialized at nominal depth 5 m.
"""

PART5_CODE = r'''# ---------- helpers reused by Part 5 ----------
def lm_scale_ratio(x, N, M, pairs=40):
    """Mean (estimated / true) inter-landmark distance over random pairs."""
    le = x[3 * N:].reshape(M, 2)
    ratios = []
    for _ in range(pairs):
        a, b = rng.integers(0, M, 2)
        if a == b:
            continue
        dt = np.linalg.norm(lms_gt[a] - lms_gt[b])
        de = np.linalg.norm(le[a] - le[b])
        if dt > 0.2:
            ratios.append(de / dt)
    return float(np.mean(ratios)) if ratios else float("nan")

# ========== Task 1: denser LC + landmark–landmark ring factors ==========
# denser loop closures
edges_loop_dense = []
for i in range(N):
    for j in range(i + 6, N):
        if np.linalg.norm(poses_gt[i, :2] - poses_gt[j, :2]) < 3.0:
            z_true = relative_pose(poses_gt[i], poses_gt[j])
            z = z_true + rng.normal(0.0, [sig_odom_t, sig_odom_t, sig_odom_th])
            z[2] = wrap(z[2])
            edges_loop_dense.append((i, j, z, Omega_pp.copy()))
# keep end-start
edges_loop_dense.append(edges_loop[-1])

# landmark–landmark edges along each blob ring (same-blob neighbors)
sig_ll = 0.08
Omega_ll = np.diag([1 / sig_ll**2, 1 / sig_ll**2])
edges_ll = []
for bi in range(len(BLOBS_GT)):
    ids = np.where(lm_blob == bi)[0]
    for t in range(len(ids)):
        a, b = int(ids[t]), int(ids[(t + 1) % len(ids)])
        z = (lms_gt[b] - lms_gt[a]) + rng.normal(0.0, sig_ll, 2)
        edges_ll.append((a, b, z, Omega_ll.copy()))

def res_ll(ma, mb, z):
    return (mb - ma) - z

def jac_ll():
    Ja = -np.eye(2)
    Jb = np.eye(2)
    return Ja, Jb

def compute_cost_ext(x, N, M, epp, epl, ell=()):
    F = compute_cost(x, N, M, epp, epl)
    for a, b, z, Om in ell:
        e = res_ll(x[lm_slice(N, a)], x[lm_slice(N, b)], z)
        F += 0.5 * float(e @ Om @ e)
    return F

def linearize_ext(x, N, M, epp, epl, ell=()):
    H, rhs = linearize(x, N, M, epp, epl)
    for ka, kb, z, Om in ell:
        ma, mb = x[lm_slice(N, ka)], x[lm_slice(N, kb)]
        e = res_ll(ma, mb, z)
        Ja, Jb = jac_ll()
        sa, sb = lm_slice(N, ka), lm_slice(N, kb)
        H[sa, sa] += Ja.T @ Om @ Ja
        H[sa, sb] += Ja.T @ Om @ Jb
        H[sb, sa] += Jb.T @ Om @ Ja
        H[sb, sb] += Jb.T @ Om @ Jb
        rhs[sa] += Ja.T @ Om @ e
        rhs[sb] += Jb.T @ Om @ e
    return H, rhs

def solve_lm_ext(x0, N, M, epp, epl, ell=(), max_iters=40, lam=1e-3, w_prior=1e6, prior0=None):
    prior0 = np.zeros(3) if prior0 is None else prior0
    x = x0.copy()
    cost = compute_cost_ext(x, N, M, epp, epl, ell)
    hist = [cost]
    H = np.eye(3 * N + 2 * M)
    for it in range(max_iters):
        H, rhs = linearize_ext(x, N, M, epp, epl, ell)
        s0 = pose_slice(0)
        H[s0, s0] += w_prior * np.eye(3)
        e0 = x[s0] - prior0
        e0[2] = wrap(e0[2])
        rhs[s0] += w_prior * e0
        diagH = np.diag(H).copy(); diagH[diagH < 1e-12] = 1e-12
        A = H + lam * np.diag(diagH)
        dx = np.linalg.solve(A, -rhs)
        x_trial = boxplus(x, dx, N)
        cost_trial = compute_cost_ext(x_trial, N, M, epp, epl, ell)
        if cost_trial < cost:
            dF = cost - cost_trial
            x, cost = x_trial, cost_trial
            hist.append(cost)
            lam = max(lam / 2, 1e-8)
            if np.linalg.norm(dx) < 1e-6 or dF < 1e-9:
                break
        else:
            lam = min(10 * lam, 1e8)
            hist.append(cost)
    return x, hist, H

t0 = time.time()
x_custom, hist_custom, _ = solve_lm_ext(
    x_init, N, M, edges_odom + edges_loop_dense, edges_pl, ell=edges_ll, prior0=X_PRIOR0
)
ate_c, lme_c = metrics(x_custom, N, M)
print("=== Task 1: custom graph (dense LC + landmark ring) ===")
print(f"solved in {time.time()-t0:.2f}s, iters={len(hist_custom)}")
print(f"dense LC edges: {len(edges_loop_dense)}, landmark-landmark: {len(edges_ll)}")
print(f"{'vanilla + LC':22s} ATE={ate2:.3f}  lmRMSE={lme2:.3f}  iters={len(hist_opt)}  Fend={hist_opt[-1]:.2e}")
print(f"{'custom graph':22s} ATE={ate_c:.3f}  lmRMSE={lme_c:.3f}  iters={len(hist_custom)}  Fend={hist_custom[-1]:.2e}")

fig, axes = plt.subplots(1, 3, figsize=(15, 5))
plot_solution(x_opt, "vanilla + LC", axes[0])
plot_solution(x_custom, "custom (dense LC + LM-LM)", axes[1])
axes[2].semilogy(hist_opt, "o-", label="vanilla+LC")
axes[2].semilogy(hist_custom, "s-", label="custom")
axes[2].legend(); axes[2].set_title("LM cost"); axes[2].set_xlabel("iteration")
plt.tight_layout(); plt.show()

# ========== Task 2: bearing-only landmark factors ==========
Omega_b = np.array([[1.0 / sig_brg**2]])
edges_bo = []
for i, k, z_rb, _ in edges_pl:
    z_b = np.array([z_rb[1]])  # keep noisy bearing only
    edges_bo.append((i, k, z_b, Omega_b.copy()))

def res_bo(xi, m, z):
    d = R2(xi[2]).T @ (m - xi[:2])
    return np.array([wrap(np.arctan2(d[1], d[0]) - z[0])])

def jac_bo(xi, m):
    dx, dy = (m - xi[:2])
    r2 = dx * dx + dy * dy
    Jp = np.zeros((1, 3)); Jm = np.zeros((1, 2))
    Jp[0, 0] = dy / r2
    Jp[0, 1] = -dx / r2
    Jp[0, 2] = -1.0
    Jm[0, 0] = -dy / r2
    Jm[0, 1] = dx / r2
    return Jp, Jm

def compute_cost_bo(x, N, M, epp, ebo):
    F = 0.0
    for i, j, z, Om in epp:
        e = res_pp(x[pose_slice(i)], x[pose_slice(j)], z)
        F += 0.5 * float(e @ Om @ e)
    for i, k, z, Om in ebo:
        e = res_bo(x[pose_slice(i)], x[lm_slice(N, k)], z)
        F += 0.5 * float(e @ Om @ e)
    return F

def linearize_bo(x, N, M, epp, ebo):
    D = 3 * N + 2 * M
    H = np.zeros((D, D)); b = np.zeros(D)
    for i, j, z, Om in epp:
        xi, xj = x[pose_slice(i)], x[pose_slice(j)]
        e = res_pp(xi, xj, z)
        Ji, Jj = jac_pp(xi, xj)
        si, sj = pose_slice(i), pose_slice(j)
        H[si, si] += Ji.T @ Om @ Ji
        H[si, sj] += Ji.T @ Om @ Jj
        H[sj, si] += Jj.T @ Om @ Ji
        H[sj, sj] += Jj.T @ Om @ Jj
        b[si] += Ji.T @ Om @ e
        b[sj] += Jj.T @ Om @ e
    for i, k, z, Om in ebo:
        xi, mk = x[pose_slice(i)], x[lm_slice(N, k)]
        e = res_bo(xi, mk, z)
        Jp, Jm = jac_bo(xi, mk)
        si, sk = pose_slice(i), lm_slice(N, k)
        H[si, si] += Jp.T @ Om @ Jp
        H[si, sk] += Jp.T @ Om @ Jm
        H[sk, si] += Jm.T @ Om @ Jp
        H[sk, sk] += Jm.T @ Om @ Jm
        b[si] += Jp.T @ Om @ e
        b[sk] += Jm.T @ Om @ e
    return H, b

def solve_lm_bo(x0, N, M, epp, ebo, max_iters=50, lam=1e-2, w_prior=1e6, prior0=None):
    prior0 = np.zeros(3) if prior0 is None else prior0
    x = x0.copy()
    cost = compute_cost_bo(x, N, M, epp, ebo)
    hist = [cost]
    H = np.eye(3 * N + 2 * M)
    for it in range(max_iters):
        H, b = linearize_bo(x, N, M, epp, ebo)
        s0 = pose_slice(0)
        H[s0, s0] += w_prior * np.eye(3)
        e0 = x[s0] - prior0
        e0[2] = wrap(e0[2])
        b[s0] += w_prior * e0
        # soft prior on landmark depth scale: pull landmarks toward init (helps gauge)
        for k in range(M):
            sk = lm_slice(N, k)
            H[sk, sk] += 1e-2 * np.eye(2)
            b[sk] += 1e-2 * (x[sk] - x0[sk])
        diagH = np.diag(H).copy(); diagH[diagH < 1e-12] = 1e-12
        A = H + lam * np.diag(diagH)
        dx = np.linalg.solve(A, -b)
        x_trial = boxplus(x, dx, N)
        cost_trial = compute_cost_bo(x_trial, N, M, epp, ebo)
        if cost_trial < cost:
            dF = cost - cost_trial
            x, cost = x_trial, cost_trial
            hist.append(cost)
            lam = max(lam / 2, 1e-8)
            if np.linalg.norm(dx) < 1e-6 or dF < 1e-9:
                break
        else:
            lam = min(10 * lam, 1e8)
            hist.append(cost)
    return x, hist, H

# bearing-only initial guess: poses from odometry, landmarks at nominal depth
DEPTH0 = 5.0
pe = np.zeros((N, 3)); pe[0] = X_PRIOR0
for i in range(N - 1):
    z = edges_odom[i][2] + rng.normal(0, [0.05, 0.05, 0.02])
    pe[i + 1] = compose(pe[i], z)
le = np.zeros((M, 2)); seen = np.zeros(M, bool)
for i, k, z, _ in edges_bo:
    if not seen[k]:
        le[k] = pe[i, :2] + R2(pe[i, 2]) @ np.array([DEPTH0 * np.cos(z[0]), DEPTH0 * np.sin(z[0])])
        seen[k] = True
le[~seen] = rng.normal(0, 1.0, (~seen).sum() * 2).reshape(-1, 2)
x_init_bo = np.concatenate([pe.ravel(), le.ravel()])

t0 = time.time()
x_bo, hist_bo, _ = solve_lm_bo(x_init_bo, N, M, edges_odom + edges_loop, edges_bo, prior0=X_PRIOR0)
ate_bo, lme_bo = metrics(x_bo, N, M)
scale_rb = lm_scale_ratio(x_opt, N, M)
scale_bo = lm_scale_ratio(x_bo, N, M)
print("=== Task 2: bearing-only factors ===")
print(f"solved in {time.time()-t0:.2f}s, iters={len(hist_bo)}")
print(f"{'range-bearing + LC':22s} ATE={ate2:.3f}  lmRMSE={lme2:.3f}  scale={scale_rb:.3f}")
print(f"{'bearing-only + LC':22s} ATE={ate_bo:.3f}  lmRMSE={lme_bo:.3f}  scale={scale_bo:.3f}")

fig, axes = plt.subplots(1, 3, figsize=(15, 5))
plot_solution(x_opt, "range-bearing + LC", axes[0])
plot_solution(x_bo, "bearing-only + LC", axes[1])
axes[2].semilogy(hist_opt, "o-", label="range-bearing")
axes[2].semilogy(hist_bo, "s-", label="bearing-only")
axes[2].legend(); axes[2].set_title("LM cost"); axes[2].set_xlabel("iteration")
plt.tight_layout(); plt.show()

print("Done Part 5.")
'''


def to_source(text: str):
    lines = text.splitlines(keepends=True)
    if lines and not lines[-1].endswith("\n"):
        lines[-1] += "\n"
    return lines


def main():
    nb = json.loads(NB_PATH.read_text())
    nb["cells"][3]["source"] = to_source(CELL3)
    nb["cells"][3]["outputs"] = []
    nb["cells"][3]["execution_count"] = None

    nb["cells"][10]["source"] = to_source(CELL10)
    nb["cells"][10]["outputs"] = []
    nb["cells"][10]["execution_count"] = None

    nb["cells"][12]["source"] = to_source(CELL12)
    nb["cells"][12]["outputs"] = []
    nb["cells"][12]["execution_count"] = None

    nb["cells"][14]["source"] = to_source(CELL14)
    nb["cells"][14]["outputs"] = []
    nb["cells"][14]["execution_count"] = None

    nb["cells"][17]["source"] = to_source(CELL17)
    nb["cells"][17]["outputs"] = []
    nb["cells"][17]["execution_count"] = None

    # clear other code outputs
    for c in nb["cells"]:
        if c["cell_type"] == "code":
            c["outputs"] = []
            c["execution_count"] = None

    # append Part 5 solution cells
    nb["cells"].append(
        {
            "cell_type": "markdown",
            "metadata": {},
            "source": to_source(PART5_MD),
        }
    )
    nb["cells"].append(
        {
            "cell_type": "code",
            "metadata": {},
            "execution_count": None,
            "outputs": [],
            "source": to_source(PART5_CODE),
        }
    )

    out = ROOT / "graph_slam_lecture_solved.ipynb"
    out.write_text(json.dumps(nb, indent=1))
    print("wrote", out)


if __name__ == "__main__":
    main()
