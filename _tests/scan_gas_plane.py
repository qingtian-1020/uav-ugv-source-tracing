#!/usr/bin/env python3
"""扫一遍狗层的浓度平面，回答"狗横穿羽流为什么只有 0.3 ppm"。

一次服务调用把所有格点全发过去（GasPosition 的 x/y/z 都是 float64[]），
比逐点调用快两个数量级。输出：
  1. z 层 >0.1 / >1 / >10 ppm 的格数与包围盒
  2. 峰位与峰值
  3. 沿狗常用路线（-13.76,-5.91 -> 8,12）的采样
"""
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from gaden_msgs.srv import GasPosition

Z = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5
STEP = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
X0, X1, Y0, Y1 = -50.0, 50.0, -40.0, 40.0


def main():
    rclpy.init()
    n = Node("gas_plane_scan")
    cli = n.create_client(GasPosition, "/odor_value")
    if not cli.wait_for_service(timeout_sec=8.0):
        print("服务 /odor_value 没起来")
        return 1

    xs = np.arange(X0, X1 + 1e-9, STEP)
    ys = np.arange(Y0, Y1 + 1e-9, STEP)
    gx, gy = np.meshgrid(xs, ys)
    px = gx.ravel().tolist()
    py = gy.ravel().tolist()
    pz = [Z] * len(px)

    req = GasPosition.Request()
    req.x, req.y, req.z = px, py, pz
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=90.0)
    resp = fut.result()
    if resp is None or not resp.positions:
        print("服务无返回")
        return 1

    print("gas_type =", list(resp.gas_type))
    nz = len(resp.positions[0].concentration)
    arr = np.array([list(p.concentration) for p in resp.positions], float)
    print("格点 %d, 每点 %d 物种" % (arr.shape[0], nz))

    for ch in range(nz):
        c = arr[:, ch].reshape(len(ys), len(xs))
        c[c < 0] = 0.0
        for lo in (0.1, 1.0, 10.0):
            m = c >= lo
            if not m.any():
                print("  [ch%d] >%-4s  0 格" % (ch, lo))
                continue
            iy, ix = np.where(m)
            print("  [ch%d] >%-4s  %5d 格  x[%.1f,%.1f] y[%.1f,%.1f]"
                  % (ch, lo, m.sum(), xs[ix].min(), xs[ix].max(),
                     ys[iy].min(), ys[iy].max()))
        k = int(np.argmax(c))
        iy, ix = divmod(k, len(xs))
        print("  [ch%d] 峰值 %.3f ppm @ (%.1f, %.1f, %.1f)"
              % (ch, c[iy, ix], xs[ix], ys[iy], Z))

    # 沿狗从联合车间到 (8,12) 的方向采样
    print("\n沿 (-13.8,-5.9) -> (8,12) 直线采样: z=%.2f" % Z)
    t = np.linspace(0, 1, 25)
    lx = -13.76 + (8 - (-13.76)) * t
    ly = -5.91 + (12 - (-5.91)) * t
    req2 = GasPosition.Request()
    req2.x, req2.y, req2.z = lx.tolist(), ly.tolist(), [Z] * len(lx)
    f2 = cli.call_async(req2)
    rclpy.spin_until_future_complete(n, f2, timeout_sec=60.0)
    r2 = f2.result()
    if r2 and r2.positions:
        a2 = np.array([list(p.concentration) for p in r2.positions], float)
        print("   i     x      y     " + "  ".join("ch%d" % i for i in range(a2.shape[1])))
        for i in range(0, len(lx), 2):
            print("  %2d %6.2f %6.2f  " % (i, lx[i], ly[i])
                  + "  ".join("%7.3f" % max(0.0, v) for v in a2[i]))
        print("  沿线最大 ch0 = %.3f ppm" % max(0.0, a2[:, 0].max()))

    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
