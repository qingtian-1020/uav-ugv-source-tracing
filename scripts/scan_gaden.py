#!/usr/bin/env python3
"""Coarse 3-D scan of a running gaden_player, for calibration and validation.

Samples a grid, then prints for each gas:
  * peak concentration and where it is
  * how many sample points are above a few ppm thresholds
  * an ASCII plan view (max over z) so the plume shape can be eyeballed

Run gaden_player first, then:  python3 scripts/scan_gaden.py [step] [z]
"""
import math
import sys

import rclpy
from rclpy.node import Node
from gaden_msgs.srv import GasPosition, WindPosition

STEP = int(sys.argv[1]) if len(sys.argv) > 1 else 5
Z = float(sys.argv[2]) if len(sys.argv) > 2 else 1.5


class Scanner(Node):
    def __init__(self):
        super().__init__("gaden_scan")
        self.gas = self.create_client(GasPosition, "odor_value")
        self.wind = self.create_client(WindPosition, "wind_value")


def call(node, cli, req):
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=60.0)
    return fut.result()


def main():
    rclpy.init()
    node = Scanner()
    for cli, name in ((node.gas, "odor_value"), (node.wind, "wind_value")):
        if not cli.wait_for_service(timeout_sec=20.0):
            print(f"service {name} unavailable")
            return 1

    xs, ys = [], []
    # 0..99, not 0..100: the environment is [0,100] and the cell centres are at
    # n+0.5, so x=100 would sample 100.5 and gaden_player rejects it with
    # "point outside the environment".
    for x in range(0, 100, STEP):
        for y in range(0, 100, STEP):
            xs.append(float(x) + 0.5)
            ys.append(float(y) + 0.5)
    zs = [Z] * len(xs)
    print(f"scanning {len(xs)} points, step={STEP} m, z={Z} m")

    greq = GasPosition.Request()
    greq.x, greq.y, greq.z = xs, ys, zs
    gres = call(node, node.gas, greq)
    if gres is None:
        print("gas service call failed")
        return 1

    names = list(gres.gas_type)
    nx = len(range(0, 100, STEP))
    for gi, gname in enumerate(names):
        vals = [c.concentration[gi] for c in gres.positions]
        peak = max(vals)
        ipk = vals.index(peak)
        nz = sum(1 for v in vals if v > 0)
        print(f"\n=== {gname} ===")
        print(f"  peak = {peak:.4e} ppm at ({xs[ipk]:.1f}, {ys[ipk]:.1f}, {Z})")
        for thr in (0.01, 0.1, 1.0, 10.0, 100.0):
            print(f"  points > {thr:7.2f} ppm : {sum(1 for v in vals if v > thr):5d}"
                  f" / {len(vals)}")

        if peak <= 0:
            continue
        # plan view, max over the scan, log-scaled single characters
        lo = math.log10(max(peak * 1e-4, 1e-12))
        hi = math.log10(peak)
        chars = " .:-=+*#%@"
        print(f"  plan view, y up, x right, log scale {10**lo:.1e}..{peak:.1e}")
        print("     " + "".join(str(x // 10 % 10) for x in range(0, 100, STEP)))
        for yi in range(nx - 1, -1, -1):
            row = ""
            for xi in range(nx):
                v = vals[yi * nx + xi]
                if v <= 0:
                    row += " "
                else:
                    t = (math.log10(v) - lo) / max(hi - lo, 1e-9)
                    row += chars[min(len(chars) - 1, max(0, int(t * (len(chars) - 1))))]
            print(f"y={yi*STEP:3d} {row}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
