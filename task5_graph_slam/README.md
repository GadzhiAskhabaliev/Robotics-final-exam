# Task 5 — Graph SLAM (lecture notebook)

Notebook from the Graph SLAM lecture with all TODOs filled, plus **Part 5 exam tasks**.

| File | Role |
|------|------|
| `graph_slam_lecture_todo_1.ipynb` | Original assignment (TODOs) |
| `graph_slam_lecture_solved.ipynb` | Completed notebook + Part 5 solutions |
| [`RESULTS.md`](RESULTS.md) | Numbers + all plots for defense |

## Run

```bash
jupyter notebook graph_slam_lecture_solved.ipynb
# or: jupyter nbconvert --to notebook --execute graph_slam_lecture_solved.ipynb
```

Needs: `numpy`, `matplotlib`, `scipy`.

## What is solved

1. SE(2) `relative_pose` / `compose`
2. Factor graph edges (odometry, loop closures, range-bearing landmarks)
3. Residuals + analytic Jacobians (FD-checked)
4. Levenberg–Marquardt solver
5. Re-solve with loop closures

## Part 5 exam tasks

1. **Custom graph** — denser spatial loop closures + landmark–landmark ring edges on each blob; compare ATE / lm RMSE / iterations / cost vs vanilla.
2. **Bearing-only** — range-bearing → bearing-only factors; landmarks at nominal depth; compare ATE, lm RMSE, and map scale ratio.

## Results (from the run)

| | ATE [m] | lm RMSE [m] |
|--|---------|-------------|
| initial | 1.056 | 1.070 |
| no LC | 0.165 | 0.180 |
| with LC | **0.086** | **0.109** |
| custom graph (5.1) | 0.086 | **0.099** |
| bearing-only (5.2) | 0.078 | **0.472** |

### World (ground truth)

![ground truth](frames/fig_00.png)

### Part 3 — init vs no loop closure

![no loop closure](frames/fig_01.png)

### Part 4 — with loop closures

![with loop closures](frames/with_loop_closures.png)

### Part 5.1 — custom graph

![custom graph](frames/part5_custom_graph.png)

### Part 5.2 — bearing-only

![bearing only](frames/part5_bearing_only.png)
