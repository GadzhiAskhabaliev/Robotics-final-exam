#!/usr/bin/env python3
"""MuJoCo Mechanism 1 draws the exam paths. The stroke is a 3D trail in the scene."""

from __future__ import annotations

from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

from delta_model import circle_2d, helix_3d, inverse
from sim_robot import SimDelta

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "frames"


def _capsule_mat(a, b):
    d = b - a
    n = np.linalg.norm(d)
    z = d / n if n > 1e-9 else np.array([0.0, 0.0, 1.0])
    tmp = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(tmp, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z]).reshape(9)


def _paint_trail(renderer, trail):
    scn = renderer.scene
    for a, b in zip(trail[:-1], trail[1:]):
        if scn.ngeom >= scn.maxgeom - 1:
            break
        mujoco.mjv_initGeom(
            scn.geoms[scn.ngeom],
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.array([0.0022, 0.5 * max(np.linalg.norm(b - a), 1e-4), 0.0]),
            0.5 * (a + b),
            _capsule_mat(a, b),
            np.array([1.0, 0.05, 0.02, 1.0]),
        )
        scn.ngeom += 1


def _label(img, title, sub):
    im = Image.fromarray(img)
    draw = ImageDraw.Draw(im)
    draw.rectangle((0, 0, im.width, 36), fill=(255, 255, 255))
    draw.text((8, 2), title, fill=(0, 0, 0))
    draw.text((8, 18), sub, fill=(40, 40, 40))
    return np.asarray(im)


def _save_gif(dest, frames):
    """One shared palette and no dither, so thin red arms do not flicker."""
    images = [Image.fromarray(f) for f in frames]
    # Palette from the last frame, where the red stroke is already drawn.
    palette = images[-1].quantize(colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    quantized = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    quantized[0].save(
        dest,
        save_all=True,
        append_images=quantized[1:],
        duration=50,
        loop=0,
        disposal=2,
        optimize=False,
    )


def run(name: str, path: np.ndarray, elevation: float, azimuth: float):
    sim = SimDelta()
    qs = []
    hint = None
    for p in path:
        hint = inverse(*p, q_hint=hint)
        qs.append(hint)
    sim.place(qs[0])

    renderer = mujoco.Renderer(sim.model, 480, 640)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.0, 0.0, -0.148]
    cam.distance = 0.16
    cam.azimuth = azimuth
    cam.elevation = elevation

    frames = []
    trail = []
    errs = []
    for i, th in enumerate(qs):
        sim.place(th)
        ee = sim.hold(th, 8)
        errs.append(np.linalg.norm(ee - path[i]))
        trail.append(sim.tip_pos())
        if i % 2:
            continue
        renderer.update_scene(sim.data, camera=cam)
        _paint_trail(renderer, trail)
        frames.append(
            _label(
                renderer.render().copy(),
                f"MuJoCo · Mechanism 1 · {name}",
                f"EE ({ee[0]:+.3f}, {ee[1]:+.3f}, {ee[2]:+.3f}) m",
            )
        )
    renderer.close()
    dest = OUT / f"mujoco_{name}.gif"
    _save_gif(dest, frames)
    view = OUT / f"mujoco_{name}_view.png"
    imageio.imwrite(view, frames[-1])
    print(f"{name}: max |EE error| {max(errs)*1000:.1f} mm  saved {dest}")


def main():
    OUT.mkdir(exist_ok=True)
    run("circle", circle_2d(), elevation=-70, azimuth=40)
    run("helix", helix_3d(), elevation=-42, azimuth=128)


if __name__ == "__main__":
    main()
