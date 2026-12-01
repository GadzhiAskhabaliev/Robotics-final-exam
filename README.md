# Robotics Final Exam

Gadzhi Askhabaliev — solutions for all three final-exam tasks.

| Task | Folder | Topic |
|------|--------|-------|
| 1 | [`task1_4dof_torques/`](task1_4dof_torques/) | 4-DoF static torques (lecture propagation) — see `SOLUTION.md` |
| 2 | [`task2_ur3_dynamics/`](task2_ur3_dynamics/) | Manipulator dynamics — UR3 Newton–Euler (I = 0) |
| 3 | [`task3_omni_gazebo/`](task3_omni_gazebo/) | Mobile robots — 3-wheel omni IK + Gazebo tracking |
| 4 | [`task4_graph_slam/`](task4_graph_slam/) | Graph SLAM lecture notebook + Part 5 exam tasks |

Each task folder includes the lecture PDF / notebook, exam brief where applicable, code, and plots.

## Quick run

```bash
# Task 1
cd task1_4dof_torques && python3 solve.py

# Task 2
cd task2_ur3_dynamics && python3 solve.py

# Task 3 offline plots
cd task3_omni_gazebo && python3 trajectories.py

# Task 3 Gazebo (ROS 2 Humble + Gazebo Classic)
cd task3_omni_gazebo && bash run_gazebo.sh rectangle   # or circle / snake

# Task 4 Graph SLAM notebook
cd task4_graph_slam && jupyter notebook graph_slam_lecture_solved.ipynb
```

## Task 3 Gazebo results

Closed-loop tracking (`frames/gazebo_*.png`):

| Trajectory | mean track error |
|------------|------------------|
| rectangle  | ~3.2 cm |
| circle     | ~3.5 cm |
| snake      | ~3.8 cm |
