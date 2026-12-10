#!/usr/bin/env python3
"""Export simple SDF box/cylinder collision geometry to STL.

Scope:
- Supports direct world models containing links and collision elements.
- Supports nested model/link/collision XYZ-RPY poses.
- Supports box and cylinder geometry.
- Does not implement SDF frame graphs, relative_to semantics,
  nested models, or mesh geometry. Those cases are reported.
"""

import argparse
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh


def safe_name(text):
    text = re.sub(r"[^A-Za-z0-9_.-]+", "_", text.strip())
    return text or "unnamed"


def read_pose(element):
    """Return a homogeneous transform for an SDF XYZ-RPY pose."""
    transform = np.eye(4)
    if element is None:
        return transform

    pose = element.find("pose")
    if pose is None or not (pose.text or "").strip():
        return transform

    if pose.get("relative_to"):
        print(
            f"WARNING: {element.tag} pose has relative_to="
            f"{pose.get('relative_to')!r}; frame semantics are not implemented.",
            file=sys.stderr,
        )

    values = [float(x) for x in pose.text.split()]
    if len(values) < 6:
        raise ValueError(f"Invalid pose on <{element.tag}>: {pose.text!r}")

    x, y, z, roll, pitch, yaw = values[:6]

    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    # R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    rotation = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])

    transform[:3, :3] = rotation
    transform[:3, 3] = [x, y, z]
    return transform


def make_geometry(geometry):
    box = geometry.find("box")
    if box is not None:
        size = box.findtext("size")
        if not size:
            raise ValueError("box is missing <size>")
        extents = np.array([float(x) for x in size.split()])
        if len(extents) != 3 or np.any(extents <= 0):
            raise ValueError(f"Invalid box size: {size!r}")
        return trimesh.creation.box(extents=extents), "box"

    cylinder = geometry.find("cylinder")
    if cylinder is not None:
        radius = float(cylinder.findtext("radius"))
        height = float(cylinder.findtext("length"))
        if radius <= 0 or height <= 0:
            raise ValueError("Cylinder radius and length must be positive")
        # 64 segments provide a reasonable first approximation.
        mesh = trimesh.creation.cylinder(
            radius=radius, height=height, sections=64
        )
        return mesh, "cylinder"

    return None, "unsupported"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--input",
        default="worlds/chemical_plant_v4.world",
        help="Input SDF world file",
    )
    parser.add_argument(
        "--output",
        default="cfd/chemical_plant/geometry_stl",
        help="Output directory",
    )
    parser.add_argument(
        "--include-ground",
        action="store_true",
        help="Export the ground collision too (normally unnecessary)",
    )
    args = parser.parse_args()

    source = Path(args.input)
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    root = ET.parse(source).getroot()
    world = root.find("world")
    if world is None:
        raise SystemExit("ERROR: no <world> element found in input SDF.")

    report = []
    exported_models = 0
    exported_collisions = 0
    skipped = 0

    for model in world.findall("model"):
        model_name = model.get("name", "unnamed_model")

        if model_name == "ground" and not args.include_ground:
            print("SKIP ground: CFD domain already has a ground boundary")
            continue

        model_tf = read_pose(model)
        pieces = []
        model_count = 0

        for link in model.findall("link"):
            link_tf = read_pose(link)

            for collision in link.findall("collision"):
                geom = collision.find("geometry")
                if geom is None:
                    print(
                        f"WARNING: {model_name}/{link.get('name')}: "
                        "collision has no geometry; skipped",
                        file=sys.stderr,
                    )
                    skipped += 1
                    continue

                try:
                    mesh, kind = make_geometry(geom)
                    if mesh is None:
                        kinds = [child.tag for child in list(geom)]
                        print(
                            f"WARNING: unsupported geometry "
                            f"{model_name}/{collision.get('name')}: {kinds}",
                            file=sys.stderr,
                        )
                        skipped += 1
                        continue

                    collision_tf = read_pose(collision)
                    mesh.apply_transform(model_tf @ link_tf @ collision_tf)

                    # Export an individual collision STL for traceability.
                    collision_name = safe_name(
                        f"{model_name}__{link.get('name', 'link')}__"
                        f"{collision.get('name', 'collision')}"
                    )
                    collision_path = output / f"{collision_name}.stl"
                    mesh.export(collision_path)

                    pieces.append(mesh)
                    model_count += 1
                    exported_collisions += 1

                    bounds = mesh.bounds
                    print(
                        f"OK {collision_path}: {kind}, "
                        f"bounds={np.round(bounds, 3).tolist()}"
                    )

                except Exception as exc:
                    print(
                        f"ERROR: {model_name}/"
                        f"{collision.get('name', 'collision')}: {exc}",
                        file=sys.stderr,
                    )
                    skipped += 1

        if pieces:
            # This combines triangle meshes; it does NOT boolean-union them.
            combined = trimesh.util.concatenate(pieces)
            combined_path = output / f"{safe_name(model_name)}.stl"
            combined.export(combined_path)
            exported_models += 1

            bounds = combined.bounds
            report.append(
                f"{model_name}: collisions={model_count}, "
                f"bounds={np.round(bounds, 3).tolist()}, "
                f"file={combined_path.name}"
            )

    report_path = output / "export_report.txt"
    report_path.write_text(
        "\n".join(report)
        + f"\n\nExported models: {exported_models}"
        + f"\nExported collision meshes: {exported_collisions}"
        + f"\nSkipped/failed geometries: {skipped}\n",
        encoding="utf-8",
    )

    print("\n========== EXPORT SUMMARY ==========")
    print(f"Input: {source}")
    print(f"Output: {output.resolve()}")
    print(f"Models exported: {exported_models}")
    print(f"Collision STLs exported: {exported_collisions}")
    print(f"Skipped/failed geometries: {skipped}")
    print(f"Report: {report_path.resolve()}")


if __name__ == "__main__":
    main()
