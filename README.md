# Robotics Final Exam

Gadzhi Askhabaliev — solutions for all three final-exam tasks.

| Task | Folder | Topic |
|------|--------|-------|
| 1 | [`task1_4dof_torques/`](task1_4dof_torques/) | Static forces / Jacobian — 4-DoF tip force → joint torques |
| 2 | [`task2_ur3_dynamics/`](task2_ur3_dynamics/) | Manipulator dynamics — UR3 Newton–Euler (I = 0) |
| 3 | [`task3_omni_gazebo/`](task3_omni_gazebo/) | Mobile robots — 3-wheel omni IK + Gazebo tracking |

Each task folder includes the lecture PDF, exam brief image, code, and (for Task 3) trajectory / Gazebo plots.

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
```

## Task 3 Gazebo results

Closed-loop tracking (`frames/gazebo_*.png`):

| Trajectory | mean track error |
|------------|------------------|
| rectangle  | ~3.2 cm |
| circle     | ~3.5 cm |
| snake      | ~3.8 cm |
