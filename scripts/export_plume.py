#!/usr/bin/env python3
"""Export the full 3-D concentration field from a running gaden_player.

    export_plume.py [--every N] [--out DIR]

Why this exists: GADEN stores its snapshots as zlib-compressed binary blobs with
a solver-specific struct header, so you cannot just `np.loadtxt` them.  The
player already knows how to decode them, and /odor_value will happily answer for
an arbitrary list of points -- so the field is dumped through the public service
instead of by re-implementing the binary layout.

The DDS message size limit makes one 300 000-point request risky, so the grid is
requested in chunks.  Output is one .npz per (species, snapshot) plus a .csv of
summary statistics that can be dropped straight into a paper.

Grid: 100 x 100 x 30 cells at 1 m, cell centres at n + 0.5.
GADEN's flat order is  index = z*(nx*ny) + x*ny + y  (see Environment::WriteToFile),
so the saved arrays use shape (nz, nx, ny) indexed [z, x, y].
"""
import argparse
import os
import re
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node

from gaden_msgs.srv import GasPosition

CHUNK = 20000


def read_occupancy(path):
    nx = ny = nz = None
    cs = None
    vals = []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if s.startswith("#num_cells"):
                nx, ny, nz = (int(v) for v in re.findall(r"\d+", s)[:3])
            elif s.startswith("#cell_size"):
                cs = float(re.findall(r"[-+]?\d*\.?\d+", s)[0])
            elif s and not s.startswith("#"):
                vals.extend(int(v) for v in re.findall(r"\d", s))
    occ = np.array(vals, dtype=np.int8).reshape(nz, nx, ny)
    return occ, nx, ny, nz, cs


class Exporter(Node):
    def __init__(self):
        super().__init__("plume_exporter")
        self.cli = self.create_client(GasPosition, "odor_value")

    def query(self, xs, ys, zs):
        req = GasPosition.Request()
        req.x, req.y, req.z = xs, ys, zs
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=120.0)
        return fut.result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--every", type=int, default=40,
                    help="export every N-th snapshot while it arrives (default 40)")
    ap.add_argument("--out", default=os.path.expanduser("~/uav_dog_plume/plume_export"))
    ap.add_argument("--cfg", default=os.path.expanduser(
        "~/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1"))
    ap.add_argument("--samples", type=int, default=6,
                    help="how many snapshots to export before stopping")
    ap.add_argument("--interval", type=float, default=2.0,
                    help="seconds between snapshots")
    args = ap.parse_args()

    occ, nx, ny, nz, cs = read_occupancy(os.path.join(args.cfg, "OccupancyGrid3D.csv"))
    print(f"grid {nx}x{ny}x{nz}  cell_size={cs}  solid={int((occ == 1).sum())}")

    # cell centres, in GADEN's flat order
    xs, ys, zs = [], [], []
    for z in range(nz):
        for x in range(nx):
            for y in range(ny):
                xs.append(x + 0.5)
                ys.append(y + 0.5)
                zs.append(z + 0.5)
    n = len(xs)
    print(f"{n} sample points, {CHUNK} per request -> "
          f"{(n + CHUNK - 1) // CHUNK} requests per snapshot")

    rclpy.init()
    node = Exporter()
    if not node.cli.wait_for_service(timeout_sec=30.0):
        sys.exit("odor_value unavailable - start gaden_player first")
    os.makedirs(args.out, exist_ok=True)

    names = None
    rows = []
    for k in range(args.samples):
        t0 = time.time()
        fields = None                      # re-created for EVERY snapshot
        for lo in range(0, n, CHUNK):
            hi = min(lo + CHUNK, n)
            res = node.query(xs[lo:hi], ys[lo:hi], zs[lo:hi])
            if res is None:
                sys.exit(f"service call failed for chunk {lo}:{hi}")
            if names is None:
                names = list(res.gas_type)
            if fields is None:
                fields = [np.zeros(n, dtype=np.float32) for _ in names]
            for gi in range(len(names)):
                vals = []
                for c in res.positions:
                    # gaden_player leaves `concentration` unset for a query point
                    # it cannot answer; treat that as zero rather than crashing.
                    cc = c.concentration
                    vals.append(cc[gi] if cc and gi < len(cc) else 0.0)
                fields[gi][lo:hi] = vals

        tag = "%03d" % k
        for gi, gname in enumerate(names):
            arr = fields[gi].reshape(nz, nx, ny)
            safe = re.sub(r"\W+", "_", gname)
            path = os.path.join(args.out, f"plume_{safe}_{tag}.npz")
            np.savez_compressed(path, conc=arr, occ=occ.astype(np.int8),
                                cell_size=cs, species=gname)
            above = int((arr > 0.1).sum())
            peak = float(arr.max())
            iz, ix, iy = np.unravel_index(int(arr.argmax()), arr.shape)
            rows.append((tag, gname, peak, ix + 0.5, iy + 0.5, iz + 0.5, above))
            print(f"  [{tag}] {gname:10s} peak={peak:10.4g} ppm at "
                  f"({ix+0.5:5.1f},{iy+0.5:5.1f},{iz+0.5:5.1f})  "
                  f"cells>0.1ppm={above:6d}  saved {os.path.basename(path)}")
        print(f"  snapshot {k} took {time.time()-t0:.1f}s")
        if k + 1 < args.samples:
            time.sleep(args.interval)

    csv = os.path.join(args.out, "summary.csv")
    with open(csv, "w") as f:
        f.write("snapshot,species,peak_ppm,peak_x,peak_y,peak_z,cells_above_0p1ppm\n")
        for r in rows:
            f.write("%s,%s,%.6e,%.1f,%.1f,%.1f,%d\n" % r)
    print(f"\nwrote {csv}")
    print("npz arrays are shape (nz, nx, ny) = (30, 100, 100), indexed [z, x, y], metres")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
