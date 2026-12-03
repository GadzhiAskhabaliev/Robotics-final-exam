# Task 5 — Graph SLAM (defense sheet)

Open notebook: `graph_slam_lecture_solved.ipynb` → scroll to **Part 5**.

| Cell | What |
|------|------|
| Part 5 exam text | original assignment |
| **Part 5 solutions** | short explanation of what we did |
| next code cell | **5.1 custom graph** |
| last code cell | **5.2 bearing-only** |

Plots also in `frames/part5_custom_graph.png`, `frames/part5_bearing_only.png`.

## One-line ideas

- **Odometry** = path from wheels (noisy).
- **Graph SLAM** = fix path + map together using constraints (edges).
- **5.1** = more edges (dense loops + landmark rings) → map a bit better.
- **5.2** = only angle to landmarks (no distance) → landmarks/scale worse.

## Numbers

| | ATE | lm RMSE | note |
|--|-----|---------|------|
| vanilla + LC | 0.086 | 0.109 | Part 4 baseline |
| custom graph | 0.086 | **0.099** | 5.1 |
| bearing-only | 0.078 | **0.472** | 5.2, scale≈0.97 |

## If professor opens the code

Point to comments at top of each Part 5 cell:

1. Custom = same LM, **new edges only** (`edges_loop_dense`, `edges_ll`).
2. Bearing-only = `res_bo` / `jac_bo` (angle only); soft landmark prior = weak scale without range.
