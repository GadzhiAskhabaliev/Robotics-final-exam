# Task 3 — 3-wheel omni-robot

Lecture: `Robotics_13_Mobile_Robots_2026.pdf` (exam slide = last task page).

## Kinematics (lecture)

Inverse (body → wheels):

\[
\begin{bmatrix}v_1\\v_2\\v_3\end{bmatrix}
=
\begin{bmatrix}
\cos\frac{\pi}{6}&-\cos\frac{\pi}{3}&-l\\
0&1&-l\\
-\cos\frac{\pi}{6}&-\cos\frac{\pi}{3}&-l
\end{bmatrix}
\begin{bmatrix}V_x\\V_y\\\omega\end{bmatrix}
,\quad
\omega_i=\frac{v_i}{R}
\]

Forward = inverse of that map; world speed via rotation by θ.

## Trajectories

Heading = tangent to the path (as required).

1. Rectangle  
2. Circle  
3. Snake  

## Run (offline)

```bash
python3 trajectories.py
```

Plots → `frames/{rectangle,circle,snake}.png`.

## Run (Gazebo)

Needs ROS 2 Humble + `gazebo_ros` (Classic).

```bash
bash run_gazebo.sh rectangle   # or: circle | snake
```

Closed-loop controller: `gazebo_run.py` (carrot look-ahead on `/odom` → `/cmd_vel`).  
Results → `frames/gazebo_*.png` / `gazebo_*.npz`.
