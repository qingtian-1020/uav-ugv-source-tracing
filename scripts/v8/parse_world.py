#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
parse_world.py  --  SDF world -> axis-aligned obstacle primitives (JSON)

Every <model> is reduced to a list of primitives in WORLD coordinates:
    box      : centre (x,y,z) + size (sx,sy,sz)
    cylinder : centre (x,y,z) + radius + length   (axis = world Z, per the
               world file, which only ever uses <cylinder> for vertical tanks)
Models with no <collision> (roads, paint, source markers) are reported
separately: they are decoration, not obstacles, and snappy must not see them.
"""
import json
import sys
import xml.etree.ElementTree as ET


def fvec(node, tag, default=None):
    if node is None:
        return default
    e = node.find(tag)
    if e is None or e.text is None:
        return default
    return [float(v) for v in e.text.split()]


def get_pose(node):
    p = node.find("pose")
    if p is None or p.text is None:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    v = [float(x) for x in p.text.split()]
    while len(v) < 6:
        v.append(0.0)
    return v


def rot_z(p, yaw):
    """rotate offset p (xy) by yaw about world Z"""
    import math
    c, s = math.cos(yaw), math.sin(yaw)
    return [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]


def axis_rpy(rpy):
    """local +z axis after Rz(yaw)*Ry(pitch)*Rx(roll) -> unit vector in world"""
    import math
    r_, p_, y_ = rpy[0], rpy[1], rpy[2]
    sx = math.sin(p_) * math.cos(r_)
    sy = -math.sin(r_)
    sz = math.cos(p_) * math.cos(r_)
    cy, syaw = math.cos(y_), math.sin(y_)
    return [cy * sx - syaw * sy, syaw * sx + cy * sy, sz]


def cyl_aabb_size(r, ln, rpy):
    """AABB extents of a cylinder (axis = local z rotated by rpy)"""
    ax = axis_rpy(rpy)
    k = max(range(3), key=lambda i: abs(ax[i]))
    if abs(ax[k]) > 0.999:            # 轴对齐：按主方向摆
        s = [2 * r, 2 * r, 2 * r]
        s[k] = ln
        return s
    return [2 * r, 2 * r, ln]         # 斜置：保守用竖圆柱包盒


def main(path, out):
    root = ET.parse(path).getroot()
    world = root.find("world")
    obstacles, decor = [], []

    for m in world.findall("model"):
        name = m.get("name")
        mpose = get_pose(m)
        colls = []
        for link in m.findall("link"):
            lpose = get_pose(link)
            for c in link.findall("collision"):
                cpose = get_pose(c)
                g = c.find("geometry")
                if g is None:
                    continue
                box = g.find("box")
                cyl = g.find("cylinder")
                sph = g.find("sphere")
                if box is not None:
                    size = fvec(box, "size", [0, 0, 0])
                    off = [lpose[i] + cpose[i] for i in range(3)]
                elif cyl is not None:
                    r = float(g.find("cylinder/radius").text)
                    ln = float(g.find("cylinder/length").text)
                    rpy = [mpose[i + 3] + lpose[i + 3] + cpose[i + 3] for i in range(3)]
                    size = cyl_aabb_size(r, ln, rpy)
                    off = [lpose[i] + cpose[i] for i in range(3)]
                elif sph is not None:
                    r = float(g.find("sphere/radius").text)
                    size = [2 * r, 2 * r, 2 * r]
                    off = [lpose[i] + cpose[i] for i in range(3)]
                else:
                    continue
                off = rot_z(off, mpose[5])
                ctr = [mpose[i] + off[i] for i in range(3)]
                colls.append({"kind": "cylinder" if cyl is not None else "box",
                              "c": [round(v, 6) for v in ctr],
                              "size": [round(v, 6) for v in size]})

        rec = {"name": name, "n_collision": len(colls),
               "prims": colls,
               "bbox": None}
        if colls:
            xs, ys, zs = [], [], []
            for c in colls:
                for i, ax in ((0, 0), (1, 1), (2, 2)):
                    xs += [c["c"][0] - c["size"][0] / 2, c["c"][0] + c["size"][0] / 2]
                    ys += [c["c"][1] - c["size"][1] / 2, c["c"][1] + c["size"][1] / 2]
                    zs += [c["c"][2] - c["size"][2] / 2, c["c"][2] + c["size"][2] / 2]
            rec["bbox"] = [round(min(xs), 3), round(max(xs), 3),
                           round(min(ys), 3), round(max(ys), 3),
                           round(min(zs), 3), round(max(zs), 3)]
            obstacles.append(rec)
        else:
            rec["pose"] = mpose
            decor.append(rec)

    out_rec = {"world": world.get("name"), "obstacles": obstacles, "decor": decor}
    with open(out, "w") as f:
        json.dump(out_rec, f, indent=1)

    print("%-24s %-6s %-40s %s" % ("model", "#prim", "bbox x0 x1 / y0 y1 / z0 z1", "kind"))
    for r in obstacles:
        b = r["bbox"]
        kinds = sorted(set(p["kind"] for p in r["prims"]))
        print("%-24s %-6d [%7.2f %7.2f] [%7.2f %7.2f] [%6.2f %6.2f]  %s"
              % (r["name"], r["n_collision"], b[0], b[1], b[2], b[3], b[4], b[5],
                 ",".join(kinds)))
    print("\n# decorated only (no collision): %d" % len(decor))
    for r in decor:
        print("   %-24s pose=%s" % (r["name"], r["pose"][:3]))
    print("\n# total collision primitives: %d in %d models"
          % (sum(r["n_collision"] for r in obstacles), len(obstacles)))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
