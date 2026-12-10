#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
site_layout.py -- Single source of truth for the 100m x 100m chemical plant site.

Origin (0,0,0) at the SOUTH-WEST corner. X east, Y north, Z up. Metres.
Dominant wind: SW, i.e. flow direction (1,1,0)/sqrt(2).

Emits three artefacts from ONE set of coordinates:
  1. worlds/chemical_plant_v5.world      -> Gazebo Harmonic SDF (box/cylinder only)
  2. cfd/site_100m/constant/triSurface/*.stl -> closed solids for snappyHexMesh
  3. cfd/site_100m/site_layout.json      -> consumed by gaden_preprocessing

Why one script: the world, the CFD surfaces and the GADEN occupancy grid MUST agree,
otherwise the wind field gets sampled inside walls. Editing this file is the only
way to change the site.

Geometry rules enforced here:
  - every obstacle is a CLOSED solid (never a single face sheet)
  - wall thickness 1.0 m (the brief), resolved by snappy level 4 (0.625 m)
  - bund wall 0.6 m thick (0.3 m would collapse to a zero-thickness baffle)
  - doors are real gaps, with a lintel box above them, so rooms stay sealed but
    remain reachable from outside
"""

import json
import os
import sys

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD_OUT = os.path.join(BASE, "worlds", "chemical_plant_v5.world")
CFD_DIR = os.path.join(BASE, "cfd", "site_100m")
STL_DIR = os.path.join(CFD_DIR, "constant", "triSurface")
JSON_OUT = os.path.join(CFD_DIR, "site_layout.json")

# --------------------------------------------------------------------------
# Global parameters
# --------------------------------------------------------------------------
SITE = 100.0
WALL_T = 1.0
DOOR_H = 4.0          # door opening height
DOOR_W = 3.0          # door opening width

SOURCE1 = (20.0, 25.0, 1.0)     # phosphorous oxychloride, heavy, inside room SW
SOURCE2 = (80.0, 50.0, 12.0)    # toluene, light, on top of tank T1

COLORS = {
    "ground":     "0.30 0.32 0.30 1",
    "road":       "0.22 0.22 0.24 1",
    "workshop":   "0.58 0.58 0.60 1",
    "roof":       "0.46 0.46 0.48 1",
    "container_r": "0.72 0.18 0.14 1",
    "container_b": "0.12 0.28 0.66 1",
    "building_c": "0.70 0.70 0.66 1",
    "tank":       "0.80 0.80 0.84 1",
    "bund":       "0.55 0.55 0.50 1",
    "src_heavy":  "0.85 0.15 0.10 1",
    "src_light":  "0.95 0.80 0.10 1",
}


# --------------------------------------------------------------------------
# Primitive builders.  A primitive is a dict; poses are absolute (no model pose).
# --------------------------------------------------------------------------
def box(cx, cy, cz, sx, sy, sz, name=""):
    return dict(kind="box", name=name, pose=(cx, cy, cz, 0, 0, 0), size=(sx, sy, sz))


def cyl(cx, cy, cz, r, h, name=""):
    return dict(kind="cylinder", name=name, pose=(cx, cy, cz, 0, 0, 0), radius=r, length=h)


def wall_along_x(y_center, x0, x1, doors=(), t=WALL_T, height=12.0, z0=0.0):
    """Wall running along X at fixed Y. doors = [(x_start, x_end), ...]."""
    return _wall_segments(x0, x1, doors, t, height, z0, vertical_axis="y", fixed=y_center)


def wall_along_y(x_center, y0, y1, doors=(), t=WALL_T, height=12.0, z0=0.0):
    """Wall running along Y at fixed X. doors = [(y_start, y_end), ...]."""
    return _wall_segments(y0, y1, doors, t, height, z0, vertical_axis="x", fixed=x_center)


def _wall_segments(a0, a1, doors, t, height, z0, vertical_axis, fixed):
    """Split a wall into solid segments plus lintels over every door gap."""
    out = []
    cuts = sorted(doors)
    cursor = a0
    for (d0, d1) in cuts:
        d0 = max(d0, a0)
        d1 = min(d1, a1)
        if d1 <= d0:
            continue
        if d0 > cursor:
            out.append(_seg(cursor, d0, z0, height, t, vertical_axis, fixed))
        if z0 + DOOR_H < height:                    # lintel above the opening
            out.append(_seg(d0, d1, z0 + DOOR_H, height, t, vertical_axis, fixed))
        cursor = d1
    if cursor < a1:
        out.append(_seg(cursor, a1, z0, height, t, vertical_axis, fixed))
    return out


def _seg(a0, a1, zb, zt, t, vertical_axis, fixed):
    cx_or_cy = (a0 + a1) / 2.0
    cz = (zb + zt) / 2.0
    length = a1 - a0
    thick = t
    height = zt - zb
    if vertical_axis == "y":       # wall runs along X, fixed Y
        return box(cx_or_cy, fixed, cz, length, thick, height)
    else:                          # wall runs along Y, fixed X
        return box(fixed, cx_or_cy, cz, thick, length, height)


# --------------------------------------------------------------------------
# Site geometry
# --------------------------------------------------------------------------
def build_site():
    """Return {model_name: {"prims": [...], "stl": bool, "color": key}}."""
    models = {}

    # ---- ground -----------------------------------------------------------
    models["ground"] = dict(
        prims=[box(SITE / 2, SITE / 2, -0.1, SITE, SITE, 0.2, "slab")],
        stl=False, color="ground",
    )

    # ---- 102 workshop: X 10..50, Y 10..40, H 12, 2x2 rooms ----------------
    X0, X1, Y0, Y1, H = 10.0, 50.0, 10.0, 40.0, 12.0
    x_mid, y_mid = 30.0, 28.0        # partitions (y_mid 25 -> 28 so SOURCE1 at y=25 stays inside)
    d_s1 = (17.5, 20.5)              # south door, room SW
    d_s2 = (37.5, 40.5)              # south door, room SE
    d_n1 = (37.5, 40.5)              # north door, room NE  -> plume exit
    d_px_s = (16.5, 19.5)            # partition x=x_mid, south part  (SW <-> SE)
    d_px_n = (34.5, 37.5)            # partition x=x_mid, north part  (NW <-> NE)
    d_py_w = (16.5, 19.5)            # partition y=y_mid, west part   (SW <-> NW)
    d_py_e = (36.5, 39.5)            # partition y=y_mid, east part   (SE <-> NE)

    ws = []
    HW = H - WALL_T          # wall height: roof slab sits ON TOP of the walls.
                             # Overlapping solids create internal surface slits at
                             # every corner, which is what produced 23k concave
                             # cells in the first mesh attempt.
    ws += wall_along_x(Y0 + WALL_T / 2, X0, X1, doors=[d_s1, d_s2], height=HW)   # south
    ws += wall_along_x(Y1 - WALL_T / 2, X0, X1, doors=[d_n1], height=HW)         # north
    ws += wall_along_y(X0 + WALL_T / 2, Y0 + WALL_T, Y1 - WALL_T, height=HW)     # west (trimmed)
    ws += wall_along_y(X1 - WALL_T / 2, Y0 + WALL_T, Y1 - WALL_T, height=HW)     # east (trimmed)
    # internal partitions, trimmed so they butt the inner wall faces
    ws += wall_along_y(x_mid, Y0 + WALL_T, Y1 - WALL_T, doors=[d_px_s, d_px_n], height=HW)
    ws += wall_along_x(y_mid, X0 + WALL_T, X1 - WALL_T, doors=[d_py_w, d_py_e], height=HW)
    # flat roof, exactly on the wall footprint
    ws.append(box((X0 + X1) / 2, (Y0 + Y1) / 2, H - WALL_T / 2,
                  X1 - X0, Y1 - Y0, WALL_T, "roof"))
    models["workshop_102"] = dict(prims=ws, stl=True, color="workshop")

    # ---- main road (replaces old A/B workshops): X 45..51, Y 42..98 -------
    # Flat visual slab only: not a CFD obstacle, not in the mesh.
    models["main_road"] = dict(
        prims=[box(48.0, 70.0, 0.02, 6.0, 56.0, 0.04, "road_slab")],
        stl=False, color="road", visual_only=True)

    # ---- container yard: between the big workshop and the main road -------
    # X 37.5..43.5, Y 55.5..62.5, 4 containers 2x2x2.5
    cs = []
    centers = [(38.5, 57.0), (42.5, 57.0), (38.5, 61.0), (42.5, 61.0)]
    for i, (cx, cy) in enumerate(centers):
        cs.append(box(cx, cy, 1.25, 2.0, 2.0, 2.5, "container_%d" % (i + 1)))
    models["containers"] = dict(prims=cs, stl=True, color="container_r")

    # ---- building C (pilot plant): X 55..75, Y 65..85, H 10 ---------------
    CX0, CX1, CY0, CY1, CH = 55.0, 75.0, 65.0, 85.0, 10.0
    bs = []
    BH = CH - WALL_T
    bs += wall_along_x(CY0 + WALL_T / 2, CX0, CX1, doors=[(63.5, 66.5)], height=BH)
    bs += wall_along_x(CY1 - WALL_T / 2, CX0, CX1, height=BH)
    bs += wall_along_y(CX0 + WALL_T / 2, CY0 + WALL_T, CY1 - WALL_T, height=BH)
    bs += wall_along_y(CX1 - WALL_T / 2, CY0 + WALL_T, CY1 - WALL_T, height=BH)
    bs.append(box((CX0 + CX1) / 2, (CY0 + CY1) / 2, CH - WALL_T / 2,
                  CX1 - CX0, CY1 - CY0, WALL_T, "roof"))
    models["building_c"] = dict(prims=bs, stl=True, color="building_c")

    # ---- storage tanks T1..T5, grouped on the central open ground ---------
    t1 = (80.0, 50.0, 3.0, 12.0)     # cx, cy, radius, height  (SOURCE2 on top)
    t2 = (80.0, 36.0, 2.5, 10.0)
    t3 = (68.0, 50.0, 2.0, 6.0)
    t4 = (68.0, 36.0, 2.0, 6.0)
    for name, t in (("tank_t1", t1), ("tank_t2", t2), ("tank_t3", t3), ("tank_t4", t4)):
        models[name] = dict(prims=[cyl(t[0], t[1], t[3] / 2, t[2], t[3], "shell")],
                            stl=True, color="tank")
    # T5: horizontal tank 8 x 3 footprint, 3 m high, centred between T1 and T2
    models["tank_t5"] = dict(prims=[box(80.0, 43.0, 1.5, 8.0, 3.0, 3.0, "shell")],
                             stl=True, color="tank")

    # ---- containment bund ring around the tank farm ------------------------
    BX0, BX1, BY0, BY1, BT, BH = 63.0, 90.0, 31.0, 57.0, 0.6, 0.8
    bs = []
    bs += wall_along_x(BY0 + BT / 2, BX0, BX1, t=BT, height=BH)
    bs += wall_along_x(BY1 - BT / 2, BX0, BX1, t=BT, height=BH)
    bs += wall_along_y(BX0 + BT / 2, BY0 + BT, BY1 - BT, t=BT, height=BH)
    bs += wall_along_y(BX1 - BT / 2, BY0 + BT, BY1 - BT, t=BT, height=BH)
    models["bund"] = dict(prims=bs, stl=True, color="bund")

    # ---- gas source markers (visual only, no collision, never in the mesh) -
    models["gas_source_1"] = dict(
        prims=[cyl(SOURCE1[0], SOURCE1[1], SOURCE1[2] + 0.5, 0.45, 1.0, "marker")],
        stl=False, color="src_heavy", visual_only=True)
    models["gas_source_2"] = dict(
        prims=[cyl(SOURCE2[0], SOURCE2[1], SOURCE2[2] + 0.4, 0.6, 0.8, "marker")],
        stl=False, color="src_light", visual_only=True)

    return models


# --------------------------------------------------------------------------
# SDF writer
# --------------------------------------------------------------------------
HEADER = """<?xml version="1.0" ?>
<!--
  chemical_plant_v5.world: GENERATED by scripts/site_layout.py, do not edit by hand.

  100 m x 100 m site. Origin at the SOUTH-WEST corner, X east, Y north, Z up.
  Dominant wind SW -> flow direction (1,1,0)/sqrt(2).

  Site layout:
    workshop_102   X 10..50, Y 10..40, H 12   walls 1.0 m, 2x2 rooms
      rooms: SW(11..29.5, 10..27.5) SE(30.5..49, 10..27.5)
             NW(11..29.5, 28.5..39) NE(30.5..49, 28.5..39)
      doors: south room SW x 17.5..20.5 | south room SE x 37.5..40.5
             north room NE x 37.5..40.5 (plume exit) | 4 internal doors
    main_road      X 45..51, Y 42..98, visual only (replaces old A/B workshops)
    containers     X 37.5..43.5, Y 55.5..62.5, 4 boxes 2x2x2.5
    building_c     X 55..75, Y 65..85, H 10, door on south wall x 63.5..66.5
    tank T1        centre (80,50) r 3 h 12   -> SOURCE2 on top
    tank T2        centre (80,36) r 2.5 h 10
    tank T3        centre (68,50) r 2 h 6
    tank T4        centre (68,36) r 2 h 6
    tank T5        horizontal box 8x3x3 at (80,43)
    bund           ring X 63..90, Y 31..57, t 0.6 h 0.8
    SOURCE1        (20, 25, 1)  room SW, heavy gas

  All obstacles are closed solids with <collision> AND <inertial> so that the
  B2 quadruped cannot fall through them. Geometry is box/cylinder only, no meshes.
-->
<sdf version="1.9">
  <world name="chemical_plant_v5">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <gravity>0 0 -9.81</gravity>

    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.65 0.72 0.80 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 60 0 0 0</pose>
      <diffuse>1.0 0.98 0.92 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.45 0.30 -1</direction>
    </light>

    <!-- ============ system plugins (Gazebo Harmonic / gz-sim 8) ============ -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
"""

FOOTER = """  </world>
</sdf>
"""


def fmt(v):
    s = ("%.4f" % v).rstrip("0").rstrip(".")
    return s if s not in ("", "-0") else "0"


def emit_world(models, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    parts = [HEADER]
    for mname, spec in models.items():
        color = COLORS[spec["color"]]
        visual_only = spec.get("visual_only", False)
        parts.append('\n    <model name="%s">\n      <static>true</static>\n      <link name="link">\n' % mname)
        for i, p in enumerate(spec["prims"]):
            px, py, pz, rr, pp, yy = p["pose"]
            pose = "%s %s %s %s %s %s" % (fmt(px), fmt(py), fmt(pz), fmt(rr), fmt(pp), fmt(yy))
            if p["kind"] == "box":
                sx, sy, sz = p["size"]
                geom = "<box><size>%s %s %s</size></box>" % (fmt(sx), fmt(sy), fmt(sz))
                inertia = ("<inertia><ixx>%.4f</ixx><iyy>%.4f</iyy><izz>%.4f</izz>"
                           "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>"
                           % (sy * sz, sx * sz, sx * sy))
            else:
                r, h = p["radius"], p["length"]
                geom = "<cylinder><radius>%s</radius><length>%s</length></cylinder>" % (fmt(r), fmt(h))
                inertia = ("<inertia><ixx>%.4f</ixx><iyy>%.4f</iyy><izz>%.4f</izz>"
                           "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>"
                           % (r * r * h, r * r * h, r * r * r * r))
            vname = p["name"] or ("geom_%d" % i)
            parts.append(
                '        <visual name="v_%s">\n'
                '          <pose>%s</pose>\n'
                '          <geometry>%s</geometry>\n'
                '          <material><ambient>%s</ambient><diffuse>%s</diffuse>'
                '<specular>0.1 0.1 0.1 1</specular></material>\n'
                '        </visual>\n' % (vname, pose, geom, color, color))
            if not visual_only:
                parts.append(
                    '        <collision name="c_%s">\n'
                    '          <pose>%s</pose>\n'
                    '          <geometry>%s</geometry>\n'
                    '        </collision>\n' % (vname, pose, geom))
        if not visual_only:
            parts.append('        <inertial><mass>1000</mass>\n'
                         '          <inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz>'
                         '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>\n')
        parts.append('      </link>\n    </model>\n')
    parts.append(FOOTER)
    with open(path, "w", encoding="utf-8") as f:
        f.write("".join(parts))
    print("[world] %s  (%d models)" % (path, len(models)))


# --------------------------------------------------------------------------
# STL writer (closed solids for snappyHexMesh)
# --------------------------------------------------------------------------
def emit_stl(models, stl_dir):
    import numpy as np
    import trimesh

    os.makedirs(stl_dir, exist_ok=True)
    for mname, spec in models.items():
        if not spec.get("stl"):
            continue
        meshes = []
        for p in spec["prims"]:
            if p["kind"] == "box":
                m = trimesh.creation.box(extents=p["size"])
            else:
                m = trimesh.creation.cylinder(radius=p["radius"], height=p["length"], sections=64)
            m.apply_translation(np.array(p["pose"][:3], dtype=float))
            meshes.append(m)
        merged = trimesh.util.concatenate(meshes)
        # keep it watertight: report if it is not
        path = os.path.join(stl_dir, "%s.stl" % mname)
        merged.export(path)
        print("[stl]   %-14s tris=%5d watertight=%s" % (mname, len(merged.faces), merged.is_watertight))
    _ = json  # keep import used


def emit_json(models, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = dict(
        site_size=SITE,
        wall_thickness=WALL_T,
        door_height=DOOR_H,
        wind=dict(direction=[0.70710678, 0.70710678, 0.0], speed_ref=5.0, z_ref=10.0, z0=0.02),
        sources=[
            dict(id=1, name="phosphorus_oxychloride", species="POCl3", xyz=list(SOURCE1),
                 rate_g_s=5.0, density_rel=4.6, kind="heavy"),
            dict(id=2, name="toluene", species="C7H8", xyz=list(SOURCE2),
                 rate_g_s=10.0, density_rel=0.87, kind="light"),
        ],
        models={k: dict(prims=v["prims"], stl=v["stl"])
                for k, v in models.items() if k != "ground"},
    )
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    print("[json]  %s" % path)


def main():
    models = build_site()
    emit_world(models, WORLD_OUT)
    emit_stl(models, STL_DIR)
    emit_json(models, JSON_OUT)
    n_solid = sum(1 for m in models.values() if m.get("stl"))
    print("\nSUMMARY: %d models, %d CFD solids, %d total primitives"
          % (len(models), n_solid, sum(len(m["prims"]) for m in models.values())))


if __name__ == "__main__":
    sys.exit(main())
