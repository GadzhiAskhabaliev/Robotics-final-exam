# Robotics Final Exam

Gadzhi Askhabaliev — solutions for all final-exam tasks.

| Exam task | Folder | Topic |
|-----------|--------|-------|
| **1** | [`task1_4dof_torques/`](task1_4dof_torques/) | 4-DoF static torques + \(J^{T}\) |
| **2** | [`task2_ur3_dynamics/`](task2_ur3_dynamics/) | UR3 Newton–Euler (\(I=0\)) |
| **3** | [`task3_omni_gazebo/`](task3_omni_gazebo/) | Omni IK/FK + Gazebo trajectories |
| **4** | [`task4_inverted_delta/`](task4_inverted_delta/) | Inverted Delta FK, workspace cloud, 2D+3D paths |
| **5** | [`task4_graph_slam/`](task4_graph_slam/) | Graph SLAM Part 5 (custom graph + bearing-only) |
| extra | [`task5_delta_ik/`](task5_delta_ik/) | Bonus Delta IK animations (spiral / triangle / circle) |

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

# Task 4 Inverted Delta workspace
cd task4_inverted_delta && python3 solve.py

# Task 5 Graph SLAM notebook
cd task4_graph_slam && jupyter notebook graph_slam_lecture_solved.ipynb

# Extra Delta IK GIFs
cd task5_delta_ik && python3 solve.py && python3 animate.py
```

## Task 3 Gazebo results

Closed-loop tracking (`frames/gazebo_*.png`):

| Trajectory | mean track error |
|------------|------------------|
| rectangle  | ~3.2 cm |
| circle     | ~3.5 cm |
| snake      | ~3.8 cm |
