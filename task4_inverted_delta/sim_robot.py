"""MuJoCo closed-chain Delta — exam Mechanism 1 (same lengths as delta_model.py)."""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from delta_model import PHIS, RC, elbows, forward

ROOT = Path(__file__).resolve().parent
XML = ROOT / "model" / "delta_mech1.xml"
HOME = np.array([0.0, 0.0, -0.129035])


def _quat_align(a, b):
    """Unit quaternion (w, x, y, z) rotating vector a onto b."""
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    c = np.cross(a, b)
    d = float(np.dot(a, b))
    if d < -0.999999:
        axis = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        axis = np.cross(a, axis)
        axis = axis / np.linalg.norm(axis)
        return np.array([0.0, axis[0], axis[1], axis[2]])
    q = np.array([1.0 + d, c[0], c[1], c[2]])
    return q / np.linalg.norm(q)


class SimDelta:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(XML))
        self.data = mujoco.MjData(self.model)
        self.platform = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "platform")
        self.tip = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tip")
        self._motor_adr = [
            self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in ("motor1", "motor2", "motor3")
        ]
        self._fore_adr = [
            self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in ("fore1_free", "fore2_free", "fore3_free")
        ]
        self._top_local = [
            self.model.site_pos[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, n)].copy()
            for n in ("fore1_top", "fore2_top", "fore3_top")
        ]

    def place(self, thetas) -> None:
        """Put every body on the analytical pose, then let the solver hold it."""
        thetas = np.asarray(thetas, float)
        P = forward(thetas)
        if P is None:
            raise ValueError("unreachable")
        E = elbows(thetas)
        d = self.data
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        d.qpos[0:3] = P - HOME
        for adr, th in zip(self._motor_adr, thetas):
            d.qpos[adr] = th
        for i, ph in enumerate(PHIS):
            ur = np.array([math.cos(ph), math.sin(ph), 0.0])
            Ci = P + RC * ur
            mid = 0.5 * (E[i] + Ci)
            adr = self._fore_adr[i]
            d.qpos[adr : adr + 3] = mid
            d.qpos[adr + 3 : adr + 7] = _quat_align(self._top_local[i], E[i] - mid)
        d.ctrl[:] = thetas
        mujoco.mj_forward(self.model, d)

    def hold(self, thetas, steps: int) -> np.ndarray:
        self.data.ctrl[:] = np.asarray(thetas, float)
        for _ in range(steps):
            mujoco.mj_step(self.model, self.data)
        return self.data.xpos[self.platform].copy()

    def ee(self) -> np.ndarray:
        return self.data.xpos[self.platform].copy()

    def tip_pos(self) -> np.ndarray:
        return self.data.site_xpos[self.tip].copy()

    def workspace(self, n_per_joint: int = 8) -> np.ndarray:
        """Drive the three motors over a grid and record the platform (sim FK)."""
        grid = np.linspace(0.05, 1.45, n_per_joint)
        pts = []
        for t1 in grid:
            for t2 in grid:
                for t3 in grid:
                    th = np.array([t1, t2, t3])
                    try:
                        self.place(th)
                    except ValueError:
                        continue
                    p = self.ee()
                    if np.isfinite(p).all():
                        pts.append(p)
        return np.asarray(pts, float)
