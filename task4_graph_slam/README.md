# Task 4 — Graph SLAM (lecture notebook)

Notebook from the Graph SLAM lecture with all TODOs filled, plus **Part 5 exam tasks**.

| File | Role |
|------|------|
| `graph_slam_lecture_todo_1.ipynb` | Original assignment (TODOs) |
| `graph_slam_lecture_solved.ipynb` | Completed notebook + Part 5 solutions |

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

## Artifacts for defense

See **`RESULTS.md`** (numbers + what to say) and `frames/`:

- `with_loop_closures.png`
- `part5_custom_graph.png`
- `part5_bearing_only.png`
