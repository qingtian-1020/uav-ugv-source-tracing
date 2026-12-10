#!/usr/bin/env python3
"""订阅运行时相机的 gz 图像话题，存成 PNG。

用法：
  python3 grab_frame.py <topic> <输出png> [超时秒]
"""
from __future__ import annotations

import os
import sys
import time

import numpy as np
from PIL import Image

from gz.msgs10.image_pb2 import Image as GzImage
from gz.transport13 import Node


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else "/inspect_cam/image"
    out = sys.argv[2] if len(sys.argv) > 2 else "/tmp/frame.png"
    timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0

    # 先确认输出目录存在：否则回调里每帧都抛 FileNotFoundError，刷屏还没结果
    out_dir = os.path.dirname(os.path.abspath(out)) or "."
    if not os.path.isdir(out_dir):
        print(f"输出目录不存在: {out_dir}")
        return 2

    got = {"n": 0, "path": None, "w": 0, "h": 0, "fmt": 0}

    node = Node()

    def cb(msg: GzImage):
        if got["n"] >= 1:
            return
        w, h = msg.width, msg.height
        raw = bytes(msg.data)
        ch = len(raw) // (w * h) if w * h else 0
        if ch == 3:
            arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 3)
        elif ch == 4:
            arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 4)[:, :, :3]
        else:
            print(f"不认识的通道数 {ch} (w={w} h={h} bytes={len(raw)})")
            return
        Image.fromarray(arr).save(out)
        got.update(n=1, path=out, w=w, h=h, fmt=ch)
        print(f"saved {out}  {w}x{h}  ch={ch}")

    if not node.subscribe(GzImage, topic, cb):
        print(f"订阅失败: {topic}")
        return 1

    t0 = time.time()
    while time.time() - t0 < timeout and got["n"] == 0:
        time.sleep(0.2)
    if got["n"] == 0:
        print(f"{timeout:.0f}s 内没收到图像，检查相机是否生成 / 渲染是否可用")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
