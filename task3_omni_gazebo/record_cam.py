#!/usr/bin/env python3
"""Record /gazebo_cam/image_raw frames while controller runs → GIF."""

from __future__ import annotations

import argparse
import threading
import time
from pathlib import Path

import numpy as np


def main():
    import rclpy
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image

    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--seconds", type=float, default=40.0)
    p.add_argument("--topic", default="/gazebo_cam/image_raw")
    args = p.parse_args()

    rclpy.init()
    node = rclpy.create_node("gazebo_cam_recorder")
    bridge = CvBridge()
    frames = []
    lock = threading.Lock()

    def cb(msg: Image):
        try:
            img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with lock:
            if len(frames) < 400:
                frames.append(img.copy())

    node.create_subscription(Image, args.topic, cb, 10)
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)

    node.destroy_node()
    rclpy.shutdown()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if not frames:
        print("NO_FRAMES")
        return 1

    # subsample ~80 frames for gif
    idx = np.linspace(0, len(frames) - 1, min(80, len(frames))).astype(int)
    try:
        import imageio.v2 as imageio

        # BGR -> RGB
        rgb = [frames[i][:, :, ::-1] for i in idx]
        imageio.mimsave(out, rgb, fps=10, loop=0)
    except Exception:
        import cv2
        from PIL import Image as PILImage

        pil = [PILImage.fromarray(frames[i][:, :, ::-1]) for i in idx]
        pil[0].save(out, save_all=True, append_images=pil[1:], duration=100, loop=0)

    still = out.with_name(out.stem.replace("_live", "_view") + ".png")
    import cv2

    cv2.imwrite(str(still), frames[len(frames) // 2])
    print("SAVED", out, "frames", len(frames), "still", still)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
