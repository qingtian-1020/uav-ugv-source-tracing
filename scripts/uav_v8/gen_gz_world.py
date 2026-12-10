#!/usr/bin/env python3
"""Generate a Gazebo Harmonic (gz-sim 8) runnable world from chemical_plant_v8.world.

The v8 world is the geometry source of truth for CFD (OpenFOAM) and GADEN.  It is
SDF 1.6 written for Gazebo Classic: `physics type="ode"`, zero <plugin> entries and
109 Classic material scripts (`file://media/materials/scripts/gazebo.material`)
which gz-sim cannot resolve.  This script performs a purely mechanical text
transform -- it never re-derives geometry -- and refuses to write output unless the
geometry fingerprint (sha256 over every <pose>/<size>/<radius>/<length> value
sequence) is byte-identical to the source.
"""

import hashlib
import re
import sys
from collections import Counter

SRC = "/home/cdb/uav_dog_plume/worlds/chemical_plant_v8.world"
DST = "/home/cdb/uav_dog_plume/worlds/chemical_plant_v8_gz.world"

# Classic material name -> (ambient rgb, diffuse rgb)
PALETTE = {
    "Gazebo/Grey": ((0.50, 0.50, 0.50), (0.55, 0.55, 0.55)),
    "Gazebo/DarkGrey": ((0.22, 0.22, 0.22), (0.28, 0.28, 0.28)),
    "Gazebo/LightGrey": ((0.68, 0.68, 0.68), (0.74, 0.74, 0.74)),
    "Gazebo/White": ((0.90, 0.90, 0.90), (0.95, 0.95, 0.95)),
    "Gazebo/Black": ((0.08, 0.08, 0.08), (0.12, 0.12, 0.12)),
    "Gazebo/Blue": ((0.10, 0.20, 0.55), (0.15, 0.30, 0.70)),
    "Gazebo/SkyBlue": ((0.20, 0.45, 0.75), (0.30, 0.55, 0.85)),
    "Gazebo/Red": ((0.55, 0.10, 0.08), (0.70, 0.15, 0.10)),
    "Gazebo/Green": ((0.10, 0.35, 0.12), (0.15, 0.50, 0.18)),
    "Gazebo/Yellow": ((0.75, 0.65, 0.10), (0.90, 0.80, 0.15)),
    "Gazebo/Orange": ((0.80, 0.40, 0.05), (0.92, 0.50, 0.08)),
    "Gazebo/Brown": ((0.35, 0.25, 0.15), (0.45, 0.32, 0.20)),
    "Gazebo/Cyan": ((0.10, 0.50, 0.55), (0.15, 0.65, 0.70)),
    "Gazebo/Magenta": ((0.55, 0.10, 0.45), (0.70, 0.15, 0.60)),
    "Gazebo/Glass": ((0.55, 0.62, 0.70), (0.68, 0.78, 0.88)),
}

PLUGINS = """    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
"""

PHYSICS = """<physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>0</real_time_update_rate>
    </physics>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>34.1510</latitude_deg>
      <longitude_deg>109.3230</longitude_deg>
      <elevation>520</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
"""

GEOM_TAGS = ("pose", "size", "radius", "length")


def geometry_fingerprint(text):
    vals = []
    for tag in GEOM_TAGS:
        for m in re.finditer(r"<%s>\s*([^<]+?)\s*</%s>" % (tag, tag), text):
            vals.append("%s:%s" % (tag, " ".join(m.group(1).split())))
    for tag in ("x", "y", "z"):
        pass
    return hashlib.sha256("\n".join(vals).encode()).hexdigest(), len(vals)


def counts(text):
    return {
        "model": len(re.findall(r"<model\s", text)),
        "pose": len(re.findall(r"<pose>", text)),
        "size": len(re.findall(r"<size>", text)),
        "visual": len(re.findall(r"<visual\s", text)),
        "collision": len(re.findall(r"<collision\s", text)),
    }


def color_for(name):
    if name in PALETTE:
        return PALETTE[name]
    h = hashlib.sha256(name.encode()).digest()
    g = 0.35 + 0.4 * (h[0] / 255.0)
    return ((g, g, g), (min(g + 0.05, 1.0),) * 3)


def main():
    with open(SRC, "r") as f:
        src = f.read()

    fp_src, n_src = geometry_fingerprint(src)
    c_src = counts(src)

    out = src
    out = out.replace('<sdf version="1.6">', '<sdf version="1.9">')
    out = out.replace("<sdf version='1.6'>", "<sdf version='1.9'>")

    # physics: drop the whole Classic ODE block, install the gz stub
    out, n_phys = re.subn(r"<physics[^>]*>.*?</physics>", PHYSICS.rstrip(), out, flags=re.S)
    if n_phys != 1:
        sys.exit("FATAL: expected exactly 1 <physics> block, found %d" % n_phys)

    # materials: Classic script -> inline ambient/diffuse
    hist = Counter()
    mat_re = re.compile(r"<material>(.*?)</material>", re.S)

    def repl(m):
        body = m.group(1)
        nm = re.search(r"<name>\s*([^<]+?)\s*</name>", body)
        if nm is None:
            return m.group(0)
        name = nm.group(1)
        hist[name] += 1
        amb, dif = color_for(name)
        tp = re.search(r"<transparency>\s*([^<]+?)\s*</transparency>", body)
        if tp is None and "Glass" in name:
            tv = "0.55"
        elif tp is not None:
            tv = tp.group(1)
        else:
            tv = None
        lines = ["<material>"]
        lines.append("              <ambient>%.3f %.3f %.3f 1</ambient>" % amb)
        lines.append("              <diffuse>%.3f %.3f %.3f 1</diffuse>" % dif)
        lines.append("              <specular>0.10 0.10 0.10 1</specular>")
        lines.append("              <emissive>0 0 0 1</emissive>")
        lines.append("            </material>")
        if tv is not None:
            # transparency is a child of <visual>, NOT of <material>
            lines.append("            <transparency>%s</transparency>" % tv)
        return "\n".join(lines)

    out, n_mat = mat_re.subn(repl, out)

    # gz system plugins right after the physics stub
    if "<plugin filename" not in out:
        out = out.replace(PHYSICS.rstrip(), PHYSICS + PLUGINS.rstrip(), 1)
    else:
        sys.exit("FATAL: source already contains <plugin>, refusing to double-inject")

    fp_dst, n_dst = geometry_fingerprint(out)
    c_dst = counts(out)

    print("physics_blocks_replaced = %d" % n_phys)
    print("material_blocks_replaced = %d" % n_mat)
    print("material_histogram = %s" % dict(hist.most_common()))
    print("geom_values  src=%d dst=%d" % (n_src, n_dst))
    print("fingerprint  src=%s" % fp_src)
    print("fingerprint  dst=%s" % fp_dst)
    for k in c_src:
        print("count %-10s src=%-5d dst=%d" % (k, c_src[k], c_dst[k]))

    if fp_src != fp_dst:
        sys.exit("FATAL: geometry fingerprint changed -- refusing to write output")
    for k in c_src:
        if c_src[k] != c_dst[k]:
            sys.exit("FATAL: %s count changed -- refusing to write output" % k)

    with open(DST, "w") as f:
        f.write(out)
    print("WROTE %s" % DST)
    print("sha256 = %s" % hashlib.sha256(out.encode()).hexdigest())

    # ---- scene world: same world + the drone on the existing helipad (12, 89) ----
    # 跟随相机：CameraTracking 的 SDF 参数名来自 libCameraTracking.so 的符号
    # （follow_target / follow_offset / follow_pgain，2026-11-02 strings 实证）。
    gui_cam = """    <gui fullscreen="0">
      <plugin filename="CameraTracking" name="CameraTracking">
        <follow_target>sjtu_quad_px4</follow_target>
        <follow_offset>-4.5 0.0 2.0</follow_offset>
        <follow_pgain>3.0</follow_pgain>
      </plugin>
      <plugin filename="CameraTrackingConfig" name="Camera Tracking Config"/>
"""
    if '<gui fullscreen="0">' in out:
        scene_src = out.replace('<gui fullscreen="0">', gui_cam.rstrip(), 1)
    else:
        scene_src = out  # 源世界没有 gui 块就不注入，相机手动开
    include = """    <include>
      <uri>model://sjtu_quad_px4</uri>
      <pose>12 89 0.35 0 0 0</pose>
    </include>

"""
    idx = scene_src.rfind("</world>")
    if idx < 0:
        sys.exit("FATAL: </world> not found")
    scene = scene_src[:idx] + include + scene_src[idx:]
    scene_path = DST.replace("_gz.world", "_uav.world")
    with open(scene_path, "w") as f:
        f.write(scene)
    print("WROTE %s" % scene_path)
    print("scene_models = %d" % len(re.findall(r"<model\s", scene)))


if __name__ == "__main__":
    main()
