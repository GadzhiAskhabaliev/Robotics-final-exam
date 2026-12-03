#!/usr/bin/env python3
"""Animate real UR3 mesh (MuJoCo) from home → Task 2 demo pose."""

from __future__ import annotations

from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from newton_euler import adjacent_transforms, newton_euler

ROOT = Path(__file__).resolve().parent
FRAMES = ROOT / "frames"

Q_HOME = np.zeros(6)
Q_DEMO = np.array([0.0, -np.pi / 4, np.pi / 3, -np.pi / 2, np.pi / 2, 0.0])
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


def fk_tip(q: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    for A in adjacent_transforms(q):
        T = T @ A
    return T


def quat_from_matrix(R: np.ndarray) -> np.ndarray:
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2.0
        q = np.array(
            [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
        )
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2.0
        q = np.zeros(4)
        q[0] = (R[k, j] - R[j, k]) / s
        q[i + 1] = 0.25 * s
        q[j + 1] = (R[i, j] + R[j, i]) / s
        q[k + 1] = (R[i, k] + R[k, i]) / s
    return q / np.linalg.norm(q)


def set_pose(model, data, q: np.ndarray) -> None:
    for name, value in zip(JOINTS, q):
        data.qpos[model.joint(name).qposadr] = float(value)
    tip = fk_tip(q)
    if model.nmocap > 0:
        data.mocap_pos[0] = tip[:3, 3]
        data.mocap_quat[0] = quat_from_matrix(tip[:3, :3])
    mujoco.mj_forward(model, data)


def interpolate_qs(q0, q1, n=64):
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    d = (q1 - q0 + np.pi) % (2 * np.pi) - np.pi
    s = 0.5 - 0.5 * np.cos(np.pi * np.linspace(0, 1, n))
    return [q0 + a * d for a in s]


def annotate(rgb: np.ndarray, text: str) -> np.ndarray:
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 18)
        font_s = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 15)
    except Exception:
        font = ImageFont.load_default()
        font_s = font
    draw.rectangle((8, 8, 632, 78), fill=(255, 255, 255, 220))
    draw.text((16, 14), "Task 2 — UR3 real mesh → demo pose", fill=(20, 20, 20), font=font)
    draw.text((16, 42), text, fill=(40, 40, 40), font=font_s)
    return np.asarray(img)


def main():
    FRAMES.mkdir(exist_ok=True)
    tau = newton_euler(Q_DEMO)
    tau_txt = "[" + ", ".join(f"{t:.2f}" for t in tau) + "] N·m"

    model = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "scene.xml"))
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=480, width=640)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.0, -0.05, 0.28]
    cam.distance = 1.55
    cam.azimuth = 135
    cam.elevation = -20

    frames = []
    qs = interpolate_qs(Q_HOME, Q_DEMO, n=64)
    for i, q in enumerate(qs):
        set_pose(model, data, q)
        renderer.update_scene(data, camera=cam)
        pct = 100.0 * i / (len(qs) - 1)
        label = f"{pct:.0f}%   τ(demo) = {tau_txt}"
        frames.append(annotate(renderer.render().copy(), label))

    # hold final pose
    frames.extend([frames[-1]] * 16)

    gif = FRAMES / "ur3_to_demo_pose.gif"
    png = FRAMES / "ur3_demo_pose.png"
    imageio.mimsave(gif, frames, fps=18, loop=0)
    Image.fromarray(frames[-1]).save(png)
    print("saved", gif)
    print("saved", png)
    print("tau(demo) =", tau)


if __name__ == "__main__":
    main()
