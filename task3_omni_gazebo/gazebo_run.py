#!/usr/bin/env python3
"""Closed-loop Gazebo tracking: follow path with heading = tangent.

Spawns are done by run_gazebo.sh at path start. This node reads /odom and
sends /cmd_vel in the robot body frame using the lecture omni IK for logs.
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np

from omni_kinematics import inverse_kinematics
from trajectories import circle, rectangle, snake, tangent_heading

ROOT = Path(__file__).resolve().parent
FRAMES = ROOT / "frames"
FRAMES.mkdir(exist_ok=True)


def path_for(name: str):
    if name == "rectangle":
        return rectangle()
    if name == "circle":
        return circle()
    if name == "snake":
        return snake()
    raise ValueError(name)


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def run_one(name: str, dt: float = 0.05, v_max: float = 0.9, w_max: float = 2.5):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    path = path_for(name)
    th = tangent_heading(path)
    # cumulative arc length for carrot look-ahead
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s_cum = np.concatenate([[0.0], np.cumsum(seg)])
    look_ahead = 0.18  # m along path

    rclpy.init()
    node = rclpy.create_node(f"omni_{name}")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)

    state = {"x": 0.0, "y": 0.0, "yaw": 0.0, "ok": False}
    poses = []

    def odom_cb(msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        state["x"], state["y"], state["yaw"], state["ok"] = p.x, p.y, yaw, True
        poses.append((p.x, p.y, yaw))

    node.create_subscription(Odometry, "/odom", odom_cb, qos_profile_sensor_data)

    t0 = time.time()
    while time.time() - t0 < 15.0 and not state["ok"]:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not state["ok"]:
        node.get_logger().error("No /odom — is planar_move plugin running?")
        node.destroy_node()
        rclpy.shutdown()
        return

    wheel_log = []
    kp_v, kp_w = 2.5, 3.0
    goal_tol = 0.08
    wp = 0
    # wall-clock budget: soft-GL Gazebo often runs ~0.1–0.3× realtime
    t_end = time.time() + 240.0
    last_log = time.time()

    while wp < len(path) and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.0)
        x, y, yaw = state["x"], state["y"], state["yaw"]

        # advance to nearest point in a FORWARD window only
        # (full-path nearest jumps to the end on closed shapes that return near start)
        if wp >= len(path):
            break
        win = min(len(path), wp + 100)
        rem = path[wp:win]
        nearest = int(np.linalg.norm(rem - np.array([x, y]), axis=1).argmin())
        wp = wp + nearest
        while wp < len(path) and math.hypot(path[wp, 0] - x, path[wp, 1] - y) < goal_tol:
            wp += 1
        if wp >= len(path):
            break

        # carrot: target a point look_ahead meters ahead along path
        target_s = min(s_cum[-1], s_cum[wp] + look_ahead)
        tgt = int(np.searchsorted(s_cum, target_s, side="left"))
        tgt = min(max(tgt, wp), len(path) - 1)

        tx, ty = path[tgt]
        ex, ey = tx - x, ty - y
        dist = math.hypot(ex, ey)
        if dist < 1e-6:
            continue
        # cruise at v_max toward carrot (P only when close)
        if dist < look_ahead:
            speed = min(v_max, kp_v * dist)
        else:
            speed = v_max
        vx_w = speed * ex / dist
        vy_w = speed * ey / dist

        yaw_des = th[tgt]
        eyaw = wrap(yaw_des - yaw)
        omega = max(-w_max, min(w_max, kp_w * eyaw))

        # world → body using ACTUAL yaw
        c, s = math.cos(yaw), math.sin(yaw)
        vx_b = c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w

        wheels = inverse_kinematics(vx_b, vy_b, omega)
        wheel_log.append(wheels)

        msg = Twist()
        msg.linear.x = float(vx_b)
        msg.linear.y = float(vy_b)
        msg.angular.z = float(omega)
        pub.publish(msg)
        if time.time() - last_log > 5.0:
            print(f"  {name} wp={wp}/{len(path)} pos=({x:.2f},{y:.2f}) v={speed:.2f}", flush=True)
            last_log = time.time()
        time.sleep(dt)

    pub.publish(Twist())
    time.sleep(0.3)
    np.savez(
        FRAMES / f"gazebo_{name}.npz",
        path_ref=path,
        heading_ref=th,
        wheels=np.asarray(wheel_log) if wheel_log else np.zeros((0, 3)),
        odom=np.asarray(poses) if poses else np.zeros((0, 3)),
    )
    err = np.nan
    if poses:
        o = np.asarray(poses)[:, :2]
        # distance of each odom point to nearest ref
        d = np.linalg.norm(o[:, None, :] - path[None, :, :], axis=2).min(axis=1)
        err = float(np.mean(d))
    print(name, "odom", len(poses), "mean_track_err_m", round(err, 4) if err == err else None)
    node.destroy_node()
    rclpy.shutdown()


def main():
    import argparse

    p = argparse.ArgumentParser()
    p.add_argument("--traj", choices=["rectangle", "circle", "snake", "all"], default="all")
    args = p.parse_args()
    names = ["rectangle", "circle", "snake"] if args.traj == "all" else [args.traj]
    for n in names:
        run_one(n)
        time.sleep(0.5)


if __name__ == "__main__":
    main()
