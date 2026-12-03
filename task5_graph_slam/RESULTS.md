# Task 5 — Graph SLAM results (for defense)

## Idea in one line

Robot drives with noisy odometry and sees landmarks → we build a **factor graph** and optimize poses + map together.

## What to open

| File | Show |
|------|------|
| `graph_slam_lecture_solved.ipynb` | scroll to **Part 5** |
| `frames/with_loop_closures.png` | vanilla with loop closures |
| `frames/part5_custom_graph.png` | custom graph comparison |
| `frames/part5_bearing_only.png` | bearing-only comparison |

## Numbers (already run)

**Loop closures help**

| | ATE [m] | lm RMSE [m] |
|--|---------|-------------|
| initial | 1.06 | 1.07 |
| no LC | 0.17 | 0.18 |
| with LC | **0.086** | **0.109** |

**Part 5.1 — custom graph** (more loop closures + landmark–landmark rings)

| | ATE | lm RMSE | iters |
|--|-----|---------|-------|
| vanilla + LC | 0.086 | 0.109 | 10 |
| custom | 0.086 | **0.099** | 10 |

→ map a bit better; trajectory about the same.

**Part 5.2 — bearing-only** (camera angle only, no range)

| | ATE | lm RMSE | scale |
|--|-----|---------|-------|
| range-bearing | 0.086 | 0.109 | 1.00 |
| bearing-only | 0.078 | **0.47** | 0.97 |

→ without distance, **landmarks get worse** (scale weaker).

## Say in English

1. *Graph SLAM jointly optimizes robot poses and landmarks with a factor graph.*
2. *Loop closures reduce drift — ATE drops from 1.06 m to 0.09 m.*
3. *Custom graph adds denser constraints; landmark RMSE improves slightly.*
4. *Bearing-only drops range; map error grows because scale is weakly observable.*
