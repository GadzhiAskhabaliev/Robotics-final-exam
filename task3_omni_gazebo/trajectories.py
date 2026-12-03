#!/usr/bin/env python3
"""Task 3: rectangle / circle / snake, heading = path tangent, lecture omni IK."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from omni_kinematics import inverse_kinematics

try:
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
except ImportError:
    plt = None


def rectangle(n=400):
    corners = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.0, 0.0]])
    pts = []
    for a, b in zip(corners[:-1], corners[1:]):
        t = np.linspace(0, 1, n // 4, endpoint=False)
        pts.append((1 - t)[:, None] * a + t[:, None] * b)
    return np.vstack(pts)


def circle(n=400, radius=2.0):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.stack([radius * np.cos(t), radius * np.sin(t)], axis=1)


def snake(n=400):
    x = np.linspace(0, 4, n)
    y = 0.5 * np.sin(np.pi * x)
    return np.stack([x, y], axis=1)


def _is_closed(path, tol=1e-6):
    return float(np.linalg.norm(path[0] - path[-1])) < tol


def path_deltas(path):
    """Segment vectors; closed paths wrap, open paths repeat the last step."""
    if _is_closed(path):
        return np.diff(path, axis=0, append=path[:1])
    d = np.diff(path, axis=0)
    return np.vstack([d, d[-1]])


def tangent_heading(path):
    d = path_deltas(path)
    return np.arctan2(d[:, 1], d[:, 0])


def world_twist(path, heading, dt=0.05):
    d = path_deltas(path)
    vx_w, vy_w = d[:, 0] / dt, d[:, 1] / dt
    dth = np.diff(heading, append=heading[-1] if not _is_closed(path) else heading[0])
    dth = (dth + np.pi) % (2 * np.pi) - np.pi
    omega = dth / dt
    c, s = np.cos(heading), np.sin(heading)
    vx_b = c * vx_w + s * vy_w
    vy_b = -s * vx_w + c * vy_w
    return vx_b, vy_b, omega


def _draw_omni(ax, x, y, yaw, scale=1.0):
    """Top-down robot matching gazebo/models/omni_robot (blue disk + red nose)."""
    R = 0.18 * scale
    artists = []
    # body
    body = Circle((x, y), R, facecolor=(0.1, 0.3, 0.8), edgecolor="k", lw=1.2, zorder=5)
    ax.add_patch(body)
    artists.append(body)
    # three omni wheels at 90°, 210°, 330° (lecture layout-ish)
    for ang0 in (np.pi / 2, np.pi / 2 + 2 * np.pi / 3, np.pi / 2 + 4 * np.pi / 3):
        a = yaw + ang0
        wx = x + 0.14 * scale * np.cos(a)
        wy = y + 0.14 * scale * np.sin(a)
        # wheel as short thick segment perpendicular to spoke
        hub = Circle((wx, wy), 0.035 * scale, facecolor="0.2", edgecolor="k", lw=0.8, zorder=6)
        ax.add_patch(hub)
        artists.append(hub)
    # red nose (heading), same as SDF visual "nose"
    c, s = np.cos(yaw), np.sin(yaw)
    nose = np.array(
        [
            [0.16 * scale, 0.0],
            [0.06 * scale, 0.04 * scale],
            [0.06 * scale, -0.04 * scale],
        ]
    )
    Rm = np.array([[c, -s], [s, c]])
    nose_w = (Rm @ nose.T).T + np.array([x, y])
    nose_poly = Polygon(nose_w, closed=True, facecolor=(0.9, 0.2, 0.1), edgecolor="k", lw=0.8, zorder=7)
    ax.add_patch(nose_poly)
    artists.append(nose_poly)
    return artists


def save_gif(name, path, out_dir, n_frames=80, fps=20):
    """Animate SDF-like omni body along path (offline preview; Gazebo plots are separate)."""
    if plt is None:
        return
    from matplotlib.animation import FuncAnimation, PillowWriter

    th = tangent_heading(path)
    idx = np.linspace(0, len(path) - 1, n_frames).astype(int)
    fig, ax = plt.subplots(figsize=(5.5, 5.5))
    ax.set_facecolor("#e8e8e8")
    ax.plot(path[:, 0], path[:, 1], "r--", lw=1.8, alpha=0.75, label="path", zorder=2)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.4)
    ax.set_title(f"{name} — omni model (offline preview)")
    ax.legend(loc="best")
    pad = 0.35
    ax.set_xlim(path[:, 0].min() - pad, path[:, 0].max() + pad)
    ax.set_ylim(path[:, 1].min() - pad, path[:, 1].max() + pad)

    trail, = ax.plot([], [], color="0.25", lw=1.4, alpha=0.85, zorder=3, label="trail")
    xs, ys = [], []
    patches = []

    # pick scale so robot readable on each path
    span = max(float(np.ptp(path[:, 0])), float(np.ptp(path[:, 1])), 1.0)
    scale = 1.0 if span > 1.5 else 0.7

    def update(frame):
        nonlocal patches
        for p in patches:
            p.remove()
        i = idx[frame]
        x, y, yaw = path[i, 0], path[i, 1], th[i]
        patches = _draw_omni(ax, x, y, yaw, scale=scale)
        xs.append(x)
        ys.append(y)
        trail.set_data(xs, ys)
        return [trail, *patches]

    anim = FuncAnimation(fig, update, frames=n_frames, interval=1000 / fps, blit=False)
    dest = out_dir / f"{name}.gif"
    anim.save(dest, writer=PillowWriter(fps=fps))
    plt.close(fig)
    print("wrote", dest)


def main():
    out = Path(__file__).resolve().parent / "frames"
    out.mkdir(exist_ok=True)
    for name, path in [("rectangle", rectangle()), ("circle", circle()), ("snake", snake())]:
        th = tangent_heading(path)
        vx, vy, w = world_twist(path, th)
        wheels = np.stack([inverse_kinematics(vx[i], vy[i], w[i]) for i in range(len(path))])
        np.savez(out / f"{name}.npz", path=path, heading=th, wheels=wheels)
        if plt is not None:
            fig, ax = plt.subplots(figsize=(5, 5))
            ax.plot(path[:, 0], path[:, 1], "r--", lw=2, label=name)
            step = max(1, len(path) // 24)
            for i in range(0, len(path), step):
                ax.arrow(
                    path[i, 0],
                    path[i, 1],
                    0.12 * np.cos(th[i]),
                    0.12 * np.sin(th[i]),
                    head_width=0.05,
                    color="b",
                    length_includes_head=True,
                )
            ax.set_aspect("equal")
            ax.grid(True)
            ax.set_title(f"{name} (heading = path tangent)")
            ax.legend()
            fig.savefig(out / f"{name}.png", dpi=140)
            plt.close(fig)
            print("wrote", out / f"{name}.png")
        save_gif(name, path, out)
        print(name, "n=", len(path), "closed=", _is_closed(path), "wheel0=", np.round(wheels[0], 3))


if __name__ == "__main__":
    main()
