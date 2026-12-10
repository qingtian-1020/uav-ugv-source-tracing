#!/usr/bin/env python3
"""Interrogate a running gaden_player and dump a small validation table.

Calls the two services the player advertises:

    /odor_value   (gaden_msgs/srv/GasPosition)  -> GasInCell[] + string[] gas_type
    /wind_value   (gaden_msgs/srv/WindPosition) -> u, v, w

The points chosen below are the ones that matter for the acceptance check:

    source 1 (20, 25, 1)     inside the workshop, where POCl3 is released
    source 2 (80, 50, 12)    tank T1 roof, where toluene is released
    south door (12, 8, 2)    the only upwind opening of the workshop
    east door  (52, 25, 2)   the downwind opening
    north-east (90, 90, 2)   far field, should be clean but wind must be sane
    mid plume  (55, 55, 2)   between the two sources, downwind of both

Usage:  ros2 run ... is not needed; just run this file with a sourced install.
        python3 scripts/probe_gaden.py
"""
import math
import sys

import rclpy
from rclpy.node import Node

from gaden_msgs.srv import GasPosition, WindPosition

POINTS = [
    ("S1 source      ", 20.0, 25.0, 1.0),
    ("S2 source      ", 80.0, 50.0, 12.0),
    ("S1 downwind 20m", 40.0, 45.0, 1.0),
    ("S2 downwind 20m", 94.0, 64.0, 2.0),
    ("south door     ", 12.0, 8.0, 2.0),
    ("east door      ", 52.0, 25.0, 2.0),
    ("mid plume      ", 55.0, 55.0, 2.0),
    ("far NE         ", 95.0, 95.0, 5.0),
]


class Prober(Node):
    def __init__(self):
        super().__init__("gaden_probe")
        self.gas = self.create_client(GasPosition, "odor_value")
        self.wind = self.create_client(WindPosition, "wind_value")

    def wait(self, cli, name, timeout=20.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f"service {name} not available")
            return False
        return True

    def call(self, cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        return fut.result()


def main():
    rclpy.init()
    node = Prober()
    ok = node.wait(node.gas, "odor_value") and node.wait(node.wind, "wind_value")
    if not ok:
        node.destroy_node()
        rclpy.shutdown()
        return 1

    xs = [p[1] for p in POINTS]
    ys = [p[2] for p in POINTS]
    zs = [p[3] for p in POINTS]

    greq = GasPosition.Request()
    greq.x, greq.y, greq.z = xs, ys, zs
    gres = node.call(node.gas, greq)

    wreq = WindPosition.Request()
    wreq.x, wreq.y, wreq.z = xs, ys, zs
    wres = node.call(node.wind, wreq)

    if gres is None or wres is None:
        node.get_logger().error("service call failed")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print("\ngas types reported by the player:", list(gres.gas_type))
    print(f"{'point':16s} {'x':>6s} {'y':>6s} {'z':>6s} "
          + " ".join(f"{g:>14s}" for g in gres.gas_type)
          + f" {'|U|':>6s} {'dir':>6s}")
    print("-" * 110)

    for i, (label, x, y, z) in enumerate(POINTS):
        cells = gres.positions[i].concentration
        conc = " ".join(f"{c:14.4e}" for c in cells)
        u, v, w = wres.u[i], wres.v[i], wres.w[i]
        spd = math.sqrt(u * u + v * v + w * w)
        direction = (math.degrees(math.atan2(v, u)) + 360.0) % 360.0 if spd > 1e-6 else float("nan")
        print(f"{label:16s} {x:6.1f} {y:6.1f} {z:6.1f} {conc} "
              f"{spd:6.2f} {direction:6.1f}")

    total = sum(sum(c.concentration) for c in gres.positions)
    print("-" * 110)
    print(f"sum of all sampled concentrations = {total:.6e}")
    print("direction is degrees CCW from +X (east); 45 deg == blowing to the north-east")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
