# Task 5 — Graph SLAM (defense sheet)

Open notebook: `graph_slam_lecture_solved.ipynb`.

| Where | What |
|-------|------|
| Part 3–4 cells | initial → no LC → with LC |
| Part 5 solutions markdown | short what/why |
| next code cell | **5.1 custom graph** |
| last code cell | **5.2 bearing-only** |

## Numbers from the run

**Loop closures help (Parts 3–4)**

| | ATE [m] | lm RMSE [m] |
|--|---------|-------------|
| initial (raw odometry) | 1.056 | 1.070 |
| no loop closure | 0.165 | 0.180 |
| with loop closure | **0.086** | **0.109** |

**Part 5.1 — custom graph** (more loops + landmark rings)

| | ATE | lm RMSE | iters |
|--|-----|---------|-------|
| vanilla + LC | 0.086 | 0.109 | 10 |
| custom | 0.086 | **0.099** | 10 |

Iterations show how many steps the optimizer needed to converge to the final solution.

**Part 5.2 — bearing-only** (angle only, no distance)

| | ATE | lm RMSE | scale |
|--|-----|---------|-------|
| range-bearing + LC | 0.086 | 0.109 | 1.00 |
| bearing-only + LC | 0.078 | **0.472** | 0.97 |

Scale is the ratio of estimated to true distances between landmarks; it drops to 0.97 without range sensors because depth is harder to observe.

## Visualizations (from the notebook)

### World (ground truth)

![ground truth](frames/fig_00.png)

### Part 3 — init vs optimized (no loop closure)

![no loop closure](frames/fig_01.png)

LM cost is the total mismatch error in the graph, which drops sharply within the first two iterations as the optimizer aligns the map.

### Part 4 — with loop closures

![with loop closures](frames/with_loop_closures.png)

### Part 5.1 — custom graph vs vanilla

![custom graph](frames/part5_custom_graph.png)

### Part 5.2 — bearing-only vs range-bearing

![bearing only](frames/part5_bearing_only.png)

## One-line ideas

- **Odometry** = path from wheels (noisy).
- **Graph SLAM** = fix path + map together using constraints (edges).
- **Loop closures** = “I came back here” → big drop in ATE.
- **5.1** = more edges → landmarks a bit better.
- **5.2** = only angle to landmarks → landmarks much worse.

## If professor opens the code

1. Custom = same LM, **new edges only** (`edges_loop_dense`, `edges_ll`).
2. Bearing-only = `res_bo` / `jac_bo` (angle only); soft landmark prior because distance is missing.
