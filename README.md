# Robotics Final Exam

Gadzhi Askhabaliev — solutions for all three final-exam tasks.

| Task | Folder | Topic |
|------|--------|-------|
| 1 | [`task1_4dof_torques/`](task1_4dof_torques/) | 4-DoF static torques (lecture propagation) — see `SOLUTION.md` |
| 2 | [`task2_ur3_dynamics/`](task2_ur3_dynamics/) | UR3 Newton–Euler dynamics (I = 0) — see `SOLUTION.md` |
| 3 | [`task3_omni_gazebo/`](task3_omni_gazebo/) | Omni IK/FK + Gazebo trajectories — see `SOLUTION.md` |
| 4 | [`task4_graph_slam/`](task4_graph_slam/) | Graph SLAM lecture notebook + Part 5 exam tasks |
| 5 | [`task5_delta_ik/`](task5_delta_ik/) | Delta robot IK on spiral / triangle / circle — see `SOLUTION.md` |

Tasks 1–3 and 5: code + `SOLUTION.md`. Task 4: notebook.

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

# Task 5 Delta IK + animations
cd task5_delta_ik && python3 solve.py && python3 animate.py
```

## Task 3 Gazebo results

Closed-loop tracking (`frames/gazebo_*.png`):

| Trajectory | mean track error |
|------------|------------------|
| rectangle  | ~3.2 cm |
| circle     | ~3.5 cm |
| snake      | ~3.8 cm |
