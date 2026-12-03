#!/usr/bin/env python3
"""Task 4 — drive a real closed-chain Delta (MuJoCo) along exam paths → GIFs.

Model: model/delta_closed.xml (closed-chain FlexPicker-style Delta).
Paths: 2D circle (Task 4.2) and 3D helix (Task 4.3), inside reachable workspace.
"""

from __future__ import annotations

import math
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
MODEL = ROOT / "model" / "delta_closed.xml"
OUT = ROOT / "delta_sim_gifs"
FRAMES = ROOT / "frames"

# Geometry matching delta_closed.xml
base_joint_pos = np.array(
    [[0.13, 0.0, 0.75], [-0.065, 0.1126, 0.75], [-0.065, -0.1126, 0.75]]
)
motor_axis = np.array([[0.0, 1.0, 0.0], [-0.866, -0.5, 0.0], [0.866, -0.5, 0.0]], float)
upper_arm_local = np.array(
    [[0.12, 0.0, -0.17], [-0.06, 0.1039, -0.17], [-0.06, -0.1039, -0.17]]
)
platform_site_local = np.array(
    [[0.07, 0.0, 0.0], [-0.035, 0.0606, 0.0], [-0.035, -0.0606, 0.0]]
)
upper_arm_length = math.sqrt(0.12**2 + 0.17**2)
lower_arm_length = 2.0 * upper_arm_length
q_min, q_max = -1.2, 0.8
for i in range(3):
    motor_axis[i] /= np.linalg.norm(motor_axis[i])

Kp, Kd, tau_limit = 140.0, 16.0, 20.0


def rotate_about_axis(v, axis, theta):
    return (
        v * math.cos(theta)
        + np.cross(axis, v) * math.sin(theta)
        + axis * np.dot(axis, v) * (1.0 - math.cos(theta))
    )


def elbow_position(arm_id, q):
    return base_joint_pos[arm_id] + rotate_about_axis(
        upper_arm_local[arm_id], motor_axis[arm_id], q
    )


def ik_error(arm_id, q, platform_pos):
    elbow = elbow_position(arm_id, q)
    site = platform_pos + platform_site_local[arm_id]
    return np.linalg.norm(elbow - site) - lower_arm_length


def solve_arm(arm_id, platform_pos, q_hint):
    qs = np.linspace(q_min, q_max, 121)
    fs = np.array([ik_error(arm_id, q, platform_pos) for q in qs])
    roots = []
    for k in range(len(qs) - 1):
        if fs[k] * fs[k + 1] > 0:
            continue
        lo, hi = qs[k], qs[k + 1]
        flo = fs[k]
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            fmid = ik_error(arm_id, mid, platform_pos)
            if flo * fmid <= 0:
                hi = mid
            else:
                lo, flo = mid, fmid
        roots.append(0.5 * (lo + hi))
    if roots:
        return min(roots, key=lambda q: abs(q - q_hint))
    return float(qs[int(np.argmin(np.abs(fs)))])


def ik(platform_pos, q_hint):
    return np.array([solve_arm(i, platform_pos, q_hint[i]) for i in range(3)])


def circle_path(n=160, radius=0.08, z=0.28):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), np.full(n, z)])


def helix_path(n=200, radius=0.06, z0=0.24, z1=0.36, turns=2.0):
    t = np.linspace(0, 2 * np.pi * turns, n)
    z = np.linspace(z0, z1, n)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t), z])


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
    qadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in motors]
    vadr = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in motors]
    ee_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "platform")

    renderer = mujoco.Renderer(model, height=480, width=640)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.0, 0.0, 0.35]
    cam.distance = 1.55
    cam.azimuth = 135
    cam.elevation = -25

    # settle at first pose
    q = ik(path[0], np.zeros(3))
    for a, qi in zip(qadr, q):
        data.qpos[a] = qi
    mujoco.mj_forward(model, data)
    for _ in range(400):
        q_des = ik(path[0], q)
        q = q_des
        for i in range(3):
            e = q_des[i] - data.qpos[qadr[i]]
            de = -data.qvel[vadr[i]]
            data.ctrl[i] = float(np.clip(Kp * e + Kd * de, -tau_limit, tau_limit))
        mujoco.mj_step(model, data)

    frames = []
    trail = []
    steps_per = 25
    for k, p_des in enumerate(path):
        q_des = ik(p_des, q)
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
        # draw trail markers into scene via overlay after render
        rgb = renderer.render().copy()
        # paint trail in image (project roughly via overlay dots using world→approx)
        img = Image.fromarray(rgb)
        draw = ImageDraw.Draw(img)
        # simple orthographic-ish overlay using camera lookat frame (approx screen map)
        for pt in trail[::2]:
            # map x,y relative to lookat into pixel (heuristic matching this camera)
            u = int(320 + (pt[0] - cam.lookat[0]) * 520)
            v = int(300 - (pt[1] - cam.lookat[1]) * 520 - (pt[2] - cam.lookat[2]) * 180)
            draw.ellipse((u - 2, v - 2, u + 2, v + 2), fill=(255, 40, 40))
        rgb = annotate(
            np.asarray(img),
            f"Task 4 — Delta MuJoCo · {name}",
            f"closed-chain sim  EE≈({ee[0]:.3f},{ee[1]:.3f},{ee[2]:.3f}) m",
        )
        frames.append(rgb)

    frames.extend([frames[-1]] * 12)
    OUT.mkdir(exist_ok=True)
    FRAMES.mkdir(exist_ok=True)
    gif = OUT / f"delta_{name}_live.gif"
    png = OUT / f"delta_{name}_view.png"
    imageio.mimsave(gif, frames, fps=16, loop=0)
    Image.fromarray(frames[len(frames) // 2]).save(png)
    # also copy into frames for SOLUTION convenience
    imageio.mimsave(FRAMES / f"sim_{name}.gif", frames, fps=16, loop=0)
    Image.fromarray(frames[len(frames) // 2]).save(FRAMES / f"sim_{name}.png")
    print("saved", gif, "frames", len(frames))
    return gif


def main():
    run_path("circle", circle_path())
    run_path("helix", helix_path())
    print("done →", OUT)


if __name__ == "__main__":
    main()
