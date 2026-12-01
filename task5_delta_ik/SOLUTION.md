# Task 5 — Delta robot inverse kinematics

Exam task (Dzmitry Tsetserukou): solve **inverse kinematics** of a Delta robot for three curves — **spiral**, **triangle**, **circle** — and **visualize link motion** in Python.

Method: lecture *Robotics 06. Kinematics of Parallel Robots* — geometric IK in the arm YZ plane, then rotate the target by $\pm 120^\circ$ for the other two legs.

## Geometry (demo)

| symbol | meaning | value |
|--------|---------|-------|
| $f$ | base triangle side | $0.30$ m |
| $e$ | platform side | $0.08$ m |
| $r_f$ | upper arm | $0.18$ m |
| $r_e$ | forearm | $0.35$ m |

## Animations (link motion)

Solid = upper arm $r_f$, dashed = forearm $r_e$, red = platform, magenta = EE trail.

### Circle

![circle](frames/circle.gif)

### Triangle

![triangle](frames/triangle.gif)

### Spiral

![spiral](frames/spiral.gif)

## Sample joint angles

From `python3 solve.py` (degrees at start of each path):

| curve | $\theta_1,\theta_2,\theta_3$ [deg] |
|-------|-------------------------------------|
| circle | $(15.3,\ 4.4,\ 25.6)$ |
| triangle | $(29.8,\ 8.3,\ 8.3)$ |
| spiral | $(8.6,\ 6.2,\ 10.9)$ |

## Code

- `delta_ik.py` — IK + link geometry
- `trajectories.py` — circle / triangle / spiral
- `animate.py` — 3D GIFs of links
- `solve.py` — print joint angles along paths

```bash
python3 solve.py
python3 animate.py
```
