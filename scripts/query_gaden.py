#!/usr/bin/env python3
"""Query gaden_player at an explicit list of points.

    query_gaden.py x1,y1,z1 x2,y2,z2 ...

Prints every species the player knows about, plus the wind.  Useful for
vertical profiles: pass the same (x, y) at a range of z.
"""
import math
import sys

import rclpy
from rclpy.node import Node
from gaden_msgs.srv import GasPosition, WindPosition


class Q(Node):
    def __init__(self):
        super().__init__("gaden_query")
        self.gas = self.create_client(GasPosition, "odor_value")
        self.wind = self.create_client(WindPosition, "wind_value")


def call(node, cli, req):
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=60.0)
    return fut.result()


def main():
    spec = sys.argv[1:]
    if not spec:
        sys.exit(__doc__)
    pts = [tuple(float(t) for t in s.split(",")) for s in spec]

    rclpy.init()
    node = Q()
    for cli, name in ((node.gas, "odor_value"), (node.wind, "wind_value")):
        if not cli.wait_for_service(timeout_sec=20.0):
            sys.exit(f"{name} unavailable - is gaden_player running?")

    req = GasPosition.Request()
    req.x = [p[0] for p in pts]
    req.y = [p[1] for p in pts]
    req.z = [p[2] for p in pts]
    gres = call(node, node.gas, req)

    wreq = WindPosition.Request()
    wreq.x, wreq.y, wreq.z = req.x, req.y, req.z
    wres = call(node, node.wind, wreq)

    names = list(gres.gas_type)
    head = f"{'x':>6s} {'y':>6s} {'z':>6s} " + " ".join(f"{n:>13s}" for n in names) + f" {'|U|':>6s}"
    print(head)
    print("-" * len(head))
    for i, (x, y, z) in enumerate(pts):
        cells = gres.positions[i].concentration
        conc = " ".join(f"{c:13.4e}" for c in cells)
        u, v, w = wres.u[i], wres.v[i], wres.w[i]
        print(f"{x:6.1f} {y:6.1f} {z:6.1f} {conc} {math.sqrt(u*u+v*v+w*w):6.2f}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
