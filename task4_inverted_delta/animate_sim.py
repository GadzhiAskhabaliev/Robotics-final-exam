#!/usr/bin/env python3
"""Task 4 — same MuJoCo Delta as workspace: draw circle / helix in closed-chain sim."""

from __future__ import annotations

from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from delta_model import circle_2d, helix_3d, ik

ROOT = Path(__file__).resolve().parent
MODEL = ROOT / "model" / "delta_closed.xml"
OUT = ROOT / "delta_sim_gifs"
FRAMES = ROOT / "frames"

Kp, Kd, tau_limit = 140.0, 16.0, 20.0


def annotate(rgb, title, subtitle):
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 18)
        font_s = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 14)
    except Exception:
        font = ImageFont.load_default()
        font_s = font
    draw.rectangle((8, 8, 630, 70), fill=(255, 255, 255, 220))
    draw.text((16, 14), title, fill=(20, 20, 20), font=font)
    draw.text((16, 40), subtitle, fill=(40, 40, 40), font=font_s)
    return np.asarray(img)


def run_path(name: str, path: np.ndarray):
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    motors = ["motor1", "motor2", "motor3"]
    qadr = [
        model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
        for n in motors
    ]
    vadr = [
        model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
        for n in motors
    ]
    ee_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "platform")

    renderer = mujoco.Renderer(model, height=480, width=640)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.0, 0.0, 0.35]
    cam.distance = 1.55
    cam.azimuth = 135
    cam.elevation = -25

    q = ik(*path[0])
    for a, qi in zip(qadr, q):
        data.qpos[a] = qi
    mujoco.mj_forward(model, data)
    for _ in range(400):
        q_des = ik(*path[0], q_hint=q)
        q = q_des
        for i in range(3):
            e = q_des[i] - data.qpos[qadr[i]]
            de = -data.qvel[vadr[i]]
            data.ctrl[i] = float(np.clip(Kp * e + Kd * de, -tau_limit, tau_limit))
        mujoco.mj_step(model, data)

    frames = []
    trail = []
    steps_per = 25
    for p_des in path:
        q_des = ik(*p_des, q_hint=q)
        q = q_des
        for _ in range(steps_per):
            for i in range(3):
                e = q_des[i] - data.qpos[qadr[i]]
                de = -data.qvel[vadr[i]]
                data.ctrl[i] = float(np.clip(Kp * e + Kd * de, -tau_limit, tau_limit))
            mujoco.mj_step(model, data)
        ee = data.xpos[ee_id].copy()
        trail.append(ee)
        renderer.update_scene(data, camera=cam)
        img = Image.fromarray(renderer.render().copy())
        draw = ImageDraw.Draw(img)
        for pt in trail[::2]:
            u = int(320 + (pt[0] - cam.lookat[0]) * 520)
            v = int(300 - (pt[1] - cam.lookat[1]) * 520 - (pt[2] - cam.lookat[2]) * 180)
            draw.ellipse((u - 2, v - 2, u + 2, v + 2), fill=(255, 40, 40))
        rgb = annotate(
            np.asarray(img),
            f"Task 4 — Delta MuJoCo · {name}",
            f"same model as workspace  EE≈({ee[0]:.3f},{ee[1]:.3f},{ee[2]:.3f}) m",
        )
        frames.append(rgb)

    frames.extend([frames[-1]] * 12)
    OUT.mkdir(exist_ok=True)
    FRAMES.mkdir(exist_ok=True)
    gif = OUT / f"delta_{name}_live.gif"
    png = OUT / f"delta_{name}_view.png"
    imageio.mimsave(gif, frames, fps=16, loop=0)
    Image.fromarray(frames[len(frames) // 2]).save(png)
    imageio.mimsave(FRAMES / f"sim_{name}.gif", frames, fps=16, loop=0)
    Image.fromarray(frames[len(frames) // 2]).save(FRAMES / f"sim_{name}.png")
    print("saved", gif)
    return gif


def main():
    run_path("circle", circle_2d())
    run_path("helix", helix_3d())
    print("done →", OUT)


if __name__ == "__main__":
    main()
