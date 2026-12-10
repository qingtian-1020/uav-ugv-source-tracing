#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_case_v4.py  --  OpenFOAM-12 case for chemical_plant_v4.world

WHY v4 NEEDS ITS OWN CASE
    v8 is a 100 x 100 m site with origin at the SW corner and a 45 deg SW wind.
    v4 is a 100 x 80 m site with the origin at its CENTRE (x -50..50, y -40..40)
    and a different obstacle set (hollow building_A / building_B, a 16 m reactor
    tower, three tanks, a pipe rack, a UAV obstacle course, a hazard pad, ruins,
    a 3 m perimeter wall with an east gate, and two 2 m walls forming the main
    road).  Re-using the v8 mesh would analyse the wrong plant.

WIND CHOICE
    SOUTH-EAST wind, meteorological 135 deg, flow direction (-1, +1, 0), i.e.
    blowing towards the north-west.  The tank farm sits at the south edge
    (y = -23) and the plume leaving tank 1 is carried north-west through the
    9 m main road (y = -10.5..-1.5), up the 26 m gap between building_A and
    building_B (x = -16.8..+9.8) and into the northern yard, so the release
    actually enters the plant instead of leaving through the east gate on the
    first 25 m.  With a 45 deg inflow two adjacent faces are inlets and the
    opposite two are outlets, so the two symmetry side patches of the old
    west-wind case become real inlet / outlet patches here.

DOMAIN
    x -80..80, y -70..70, z 0..60  (30 m fetch, 30 m wake, 30 m either side,
    3.75 x the 16 m reactor tower).  Base cell 4 m, level 1 = 2 m everywhere,
    level 2 = 1 m over the site (= the GADEN sampling grid), level 3 = 0.5 m on
    buildings, level 4 = 0.25 m on the 0.25-0.5 m thick walls so snappy cannot
    lose them.

    Axis-aligned box with a 45 deg inflow:  inletE (x = +80) and inletS
    (y = -70) are velocity inlets, outletW (x = -80) and outletN (y = +70) are
    pressure outlets, top = symmetry, ground = wall.
"""
import json
import math
import os
import shutil
import sys

BASE = os.path.expanduser("~/uav_dog_plume")
GEOM = os.path.join(BASE, "worlds", "v4_geometry.json")
CASE = os.path.join(BASE, "cfd", "site_v4")
SRC = os.path.join(BASE, "cfd", "site_100m_v8")

X0, X1 = -80.0, 80.0
Y0, Y1 = -70.0, 70.0
Z0, Z1 = 0.0, 60.0
NX, NY, NZ = 40, 35, 15            # dx = dy = dz = 4.0 m

UREF = 4.0                         # m/s at Zref, along (-1,+1,0)/sqrt(2)
UXY = UREF / math.sqrt(2.0)        # 2.828 m/s per horizontal component
ZREF = 10.0
Z0_ROUGH = 0.02
KAPPA = 0.4
CMU = 0.09
USTAR = KAPPA * UREF / math.log(ZREF / Z0_ROUGH)
K_REF = USTAR ** 2 / math.sqrt(CMU)
EPS_REF = USTAR ** 3 / (KAPPA * (ZREF + Z0_ROUGH))

# name -> (obstacle name prefixes, refinement level on the surface)
GROUPS = [
    ("bldg_a", ("building_A",),                 3),
    ("bldg_b", ("building_B",),                 3),
    ("tower",  ("reactor_tower",),              2),
    ("tanks",  ("storage_tank",),               2),
    ("rack",   ("pipe_rack",),                  2),
    ("course", ("uav_obstacle_course",),        2),
    ("hazard", ("hazard_area",),                2),
    ("ruins",  ("ruins",),                      2),
    ("walls",  ("outer_wall", "main_road_walls"), 4),
]
SKIP = ("ground",)
PATCH_RE = '"(' + "|".join(g[0] for g in GROUPS) + ')"'

HDR = """/*--------------------------------*- C++ -*----------------------------------*\\
  =========                 |
  \\\\      /  F ield         | OpenFOAM: The Open Source CFD Toolbox
   \\\\    /   O peration     | Website:  https://openfoam.org
    \\\\  /    A nd           | Version:  12
     \\\\/     M anipulation  |
\\*---------------------------------------------------------------------------*/
FoamFile
{
    format      ascii;
    class       %s;
    object      %s;
}
// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * //
"""


# ------------------------------------------------------------- STL utils ----
def _tri(out, a, b, c, n):
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    cr = [u[1] * v[2] - u[2] * v[1],
          u[2] * v[0] - u[0] * v[2],
          u[0] * v[1] - u[1] * v[0]]
    if cr[0] * n[0] + cr[1] * n[1] + cr[2] * n[2] < 0:
        b, c = c, b
    out.append("  facet normal %.6f %.6f %.6f" % n)
    out.append("    outer loop")
    for p in (a, b, c):
        out.append("      vertex %.6f %.6f %.6f" % p)
    out.append("    endloop")
    out.append("  endfacet")


def box_solid(out, c, s):
    x0, x1 = c[0] - s[0] / 2, c[0] + s[0] / 2
    y0, y1 = c[1] - s[1] / 2, c[1] + s[1] / 2
    z0, z1 = c[2] - s[2] / 2, c[2] + s[2] / 2
    faces = [
        (((x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)), (-1, 0, 0)),
        (((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)), (1, 0, 0)),
        (((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)), (0, -1, 0)),
        (((x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)), (0, 1, 0)),
        (((x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)), (0, 0, -1)),
        (((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)), (0, 0, 1)),
    ]
    for q, n in faces:
        _tri(out, q[0], q[1], q[2], n)
        _tri(out, q[0], q[2], q[3], n)


def cyl_solid(out, c, s, nseg=48):
    cx, cy = c[0], c[1]
    r = s[0] / 2.0
    z0, z1 = c[2] - s[2] / 2, c[2] + s[2] / 2
    pts = [(cx + r * math.cos(2 * math.pi * k / nseg),
            cy + r * math.sin(2 * math.pi * k / nseg)) for k in range(nseg)]
    for k in range(nseg):
        ax, ay = pts[k]
        bx, by = pts[(k + 1) % nseg]
        nx, ny = (ax - cx) + (bx - cx), (ay - cy) + (by - cy)
        ln = math.hypot(nx, ny)
        n = (nx / ln, ny / ln, 0.0)
        _tri(out, (ax, ay, z0), (bx, by, z0), (bx, by, z1), n)
        _tri(out, (ax, ay, z0), (bx, by, z1), (ax, ay, z1), n)
    top, bot = (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)
    for k in range(nseg):
        ax, ay = pts[k]
        bx, by = pts[(k + 1) % nseg]
        _tri(out, (cx, cy, z1), (ax, ay, z1), (bx, by, z1), top)
        _tri(out, (cx, cy, z0), (bx, by, z0), (ax, ay, z0), bot)


def write_group_stl(path, prims):
    name = os.path.basename(path).split(".")[0]
    out = ["solid %s" % name]
    for p in prims:
        if p["kind"] == "cylinder":
            cyl_solid(out, p["c"], p["size"])
        else:
            box_solid(out, p["c"], p["size"])
    out.append("endsolid %s" % name)
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(out) + "\n")
    return len(prims)


# ---------------------------------------------------------------- dicts -----
def blockmesh():
    return HDR % ("dictionary", "blockMeshDict") + """
scale   1;

// 100 x 80 m site (x -50..50, y -40..40) inside a 160 x 140 x 60 m box:
// 30 m of fetch upwind (west), 30 m of wake (east), 30 m either side,
// height 60 m = 3.75 x the 16 m reactor tower.
vertices
(
    (-80 -70   0)   // 0  SW bottom
    ( 80 -70   0)   // 1  SE bottom
    ( 80  70   0)   // 2  NE bottom
    (-80  70   0)   // 3  NW bottom
    (-80 -70  60)   // 4  SW top
    ( 80 -70  60)   // 5  SE top
    ( 80  70  60)   // 6  NE top
    (-80  70  60)   // 7  NW top
);

blocks
(
    // 4 m base cell: level 1 = 2 m, level 2 = 1 m (GADEN grid),
    // level 3 = 0.5 m (buildings), level 4 = 0.25 m (0.25 m walls).
    hex (0 1 2 3 4 5 6 7) (%d %d %d) simpleGrading (1 1 1)
);

edges
(
);

// SOUTH-EAST wind: flow direction (-1,1,0), 4.0 m/s at 10 m.
// x = +80 (E) and y = -70 (S) face the inflow; x = -80 (W) and y = +70 (N)
// are the outlets.  A 45 deg inflow means no side can be a symmetry plane.
boundary
(
    inletE
    {
        type patch;
        faces ((1 2 6 5));
    }

    inletS
    {
        type patch;
        faces ((0 1 5 4));
    }

    outletW
    {
        type patch;
        faces ((0 4 7 3));
    }

    outletN
    {
        type patch;
        faces ((3 7 6 2));
    }

    ground
    {
        type wall;
        faces ((0 3 2 1));
    }

    top
    {
        type symmetryPlane;
        faces ((4 5 6 7));
    }
);

mergePatchPairs
(
);

// ************************************************************************* //
""" % (NX, NY, NZ)


def snappy():
    geo = "\n".join('    %-9s { type triSurfaceMesh; file "%s.stl"; }'
                    % (g, g) for g, _, _ in GROUPS)
    feats = "\n".join('        { file "%s.eMesh"; level %d; }' % (g, lv)
                      for g, _, lv in GROUPS)
    refs = "\n".join('        %-9s { level (%d %d); patchInfo { type wall; } }'
                     % (g, lv, lv) for g, _, lv in GROUPS)
    return HDR % ("dictionary", "snappyHexMeshDict") + """
castellatedMesh true;
snap            true;
addLayers       false;      // wall functions (y+ ~ 1e4) - no layer needed

// Every STL is generated by scripts/v4/make_case_v4.py from the SAME collision
// primitives Gazebo uses, so the CFD obstacles and the GADEN voxeliser cannot
// disagree about where a wall is.
geometry
{
%s
    // refinement volumes
    boxAll  { type searchableBox; min (-80 -70  0); max (80 70 60); }
    boxSite { type searchableBox; min (-55 -45  0); max (55 45 22); }
}

castellatedMeshControls
{
    maxLocalCells       1500000;
    maxGlobalCells      3000000;
    minRefinementCells  10;
    maxLoadUnbalance    0.10;
    nCellsBetweenLevels 3;

    features
    (
%s
    );

    // base cell 4 m -> level 3 = 0.50 m, level 4 = 0.25 m.
    // The perimeter wall is 0.50 m thick and the road walls 0.25 m; at level 4
    // a 0.25 m wall is exactly one cell thick.
    refinementSurfaces
    {
%s
    }

    refinementRegions
    {
        boxAll  { mode inside; level 1; }   // 2.0 m - whole domain
        boxSite { mode inside; level 2; }   // 1.0 m - the GADEN sampling grid
    }

    resolveFeatureAngle 30;
    locationInMesh (5.3 5.3 2.1);   // free air in the central yard
    allowFreeStandingZoneFaces true;
}

snapControls
{
    nSmoothPatch        3;
    tolerance           1.0;
    nSolveIter          100;
    nRelaxIter          5;
    nFeatureSnapIter    15;
    explicitFeatureSnap true;
    implicitFeatureSnap false;
    multiRegionFeatureSnap false;
}

meshQualityControls
{
    maxNonOrtho         65;
    maxBoundarySkewness 20;
    maxInternalSkewness 4;
    maxConcave          70;
    minVol              1e-13;
    minTetQuality       1e-15;
    minArea             -1;
    minTwist            0.02;
    minDeterminant      0.001;
    minFaceWeight       0.02;
    minVolRatio         0.01;
    minTriangleTwist    -1;
    nSmoothScale        6;
    errorReduction      0.60;
}

debug           0;
mergeTolerance  1e-6;

// ************************************************************************* //
""" % (geo, feats, refs)


def surface_features():
    lst = "\n".join('    "%s.stl"' % g for g, _, _ in GROUPS)
    return HDR % ("dictionary", "surfaceFeaturesDict") + """
surfaces
(
%s
);

#includeEtc "caseDicts/surface/surfaceFeaturesDict.cfg"
""" % lst


def f_u():
    # A 45 deg inflow enters through TWO adjacent faces.  Both carry the full
    # atmospheric boundary layer, otherwise the corner column where inletE and
    # inletS meet sees a discontinuity and keeps a spurious diagonal streak of
    # speed for hundreds of iterations.
    blk = """
    %s
    {
        type            atmBoundaryLayerInletVelocity;
        flowDir         (-1 1 0);
        zDir            (0 0 1);
        Uref            %g;
        Zref            %g;
        z0              uniform %g;
        zGround         uniform 0;
        value           uniform (-%g %g 0);
    }
"""
    body = (blk % ("inletE", UREF, ZREF, Z0_ROUGH, UXY, UXY)
            + blk % ("inletS", UREF, ZREF, Z0_ROUGH, UXY, UXY)
            + """
    outletW { type pressureInletOutletVelocity; value uniform (0 0 0); }
    outletN { type pressureInletOutletVelocity; value uniform (0 0 0); }

    top     { type symmetryPlane; }

    ground  { type noSlip; }

    %s { type noSlip; }

    #includeEtc "caseDicts/setConstraintTypes"
}
""" % PATCH_RE)
    return (HDR % ("volVectorField", "U") + """
dimensions      [0 1 -1 0 0 0 0];

internalField   uniform (-%g %g 0);

boundaryField
{""" % (UXY, UXY) + body)


def f_p():
    return HDR % ("volScalarField", "p") + """
dimensions      [0 2 -2 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inletE  { type zeroGradient; }
    inletS  { type zeroGradient; }

    outletW { type totalPressure; p0 uniform 0; value uniform 0; }
    outletN { type totalPressure; p0 uniform 0; value uniform 0; }

    top     { type symmetryPlane; }

    ground  { type zeroGradient; }

    %s { type zeroGradient; }

    #includeEtc "caseDicts/setConstraintTypes"
}
""" % PATCH_RE


def f_k():
    return HDR % ("volScalarField", "k") + """
dimensions      [0 2 -2 0 0 0 0];

internalField   uniform %g;

boundaryField
{
    inletE
    {
        type            atmBoundaryLayerInletK;
        flowDir         (-1 1 0);
        zDir            (0 0 1);
        Uref            %g;
        Zref            %g;
        z0              uniform %g;
        zGround         uniform 0;
        value           uniform %g;
    }

    inletS
    {
        type            atmBoundaryLayerInletK;
        flowDir         (-1 1 0);
        zDir            (0 0 1);
        Uref            %g;
        Zref            %g;
        z0              uniform %g;
        zGround         uniform 0;
        value           uniform %g;
    }

    outletW { type inletOutlet; inletValue uniform %g; value uniform %g; }
    outletN { type inletOutlet; inletValue uniform %g; value uniform %g; }

    top     { type symmetryPlane; }

    ground  { type kqRWallFunction; value uniform %g; }

    %s { type kqRWallFunction; value uniform %g; }

    #includeEtc "caseDicts/setConstraintTypes"
}
""" % (K_REF, UREF, ZREF, Z0_ROUGH, K_REF, UREF, ZREF, Z0_ROUGH, K_REF,
       K_REF, K_REF, K_REF, K_REF, K_REF, PATCH_RE, K_REF)


def f_eps():
    return HDR % ("volScalarField", "epsilon") + """
dimensions      [0 2 -3 0 0 0 0];

internalField   uniform %g;

boundaryField
{
    inletE
    {
        type            atmBoundaryLayerInletEpsilon;
        flowDir         (-1 1 0);
        zDir            (0 0 1);
        Uref            %g;
        Zref            %g;
        z0              uniform %g;
        zGround         uniform 0;
        value           uniform %g;
    }

    inletS
    {
        type            atmBoundaryLayerInletEpsilon;
        flowDir         (-1 1 0);
        zDir            (0 0 1);
        Uref            %g;
        Zref            %g;
        z0              uniform %g;
        zGround         uniform 0;
        value           uniform %g;
    }

    outletW { type inletOutlet; inletValue uniform %g; value uniform %g; }
    outletN { type inletOutlet; inletValue uniform %g; value uniform %g; }

    top     { type symmetryPlane; }

    ground  { type epsilonWallFunction; value uniform %g; }

    %s { type epsilonWallFunction; value uniform %g; }

    #includeEtc "caseDicts/setConstraintTypes"
}
""" % (EPS_REF, UREF, ZREF, Z0_ROUGH, EPS_REF, UREF, ZREF, Z0_ROUGH, EPS_REF,
       EPS_REF, EPS_REF, EPS_REF, EPS_REF, EPS_REF, PATCH_RE, EPS_REF)


def f_nut():
    return HDR % ("volScalarField", "nut") + """
dimensions      [0 2 -1 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inletE  { type calculated; value uniform 0; }
    inletS  { type calculated; value uniform 0; }
    outletW { type calculated; value uniform 0; }
    outletN { type calculated; value uniform 0; }

    top     { type symmetryPlane; }

    ground
    {
        type            nutkAtmRoughWallFunction;
        z0              uniform %g;
        value           uniform 0;
    }

    %s { type nutkWallFunction; value uniform 0; }

    #includeEtc "caseDicts/setConstraintTypes"
}
""" % (Z0_ROUGH, PATCH_RE)


# ------------------------------------------------------------------ main ----
def main():
    if not os.path.exists(GEOM):
        sys.exit("missing geometry: %s" % GEOM)
    if not os.path.isdir(SRC):
        sys.exit("missing template case: %s" % SRC)
    geo = json.load(open(GEOM))
    by_name = {o["name"]: o for o in geo["obstacles"]}

    if os.path.isdir(CASE):
        shutil.rmtree(CASE)

    def ignore(d, names):
        drop = set()
        for n in names:
            if (n == "polyMesh" or n == "triSurface" or n == "postProcessing"
                    or n.startswith("processor") or n.startswith("log.")
                    or n == "constant/polyMesh"):
                drop.add(n)
            if d.endswith("constant") and n in ("polyMesh", "triSurface"):
                drop.add(n)
        return drop

    shutil.copytree(SRC, CASE, ignore=ignore)
    # v8 carries a system/functions with surfaceFieldValue flux monitors on
    # patches that do not exist here, and it takes precedence over
    # controlDict/functions -> foamRun dies with "Unknown function type".
    if os.path.exists(os.path.join(CASE, "system", "functions")):
        os.remove(os.path.join(CASE, "system", "functions"))
    for d in ("constant/triSurface", "0", "system"):
        os.makedirs(os.path.join(CASE, d), exist_ok=True)

    # ---- STL per patch -------------------------------------------------
    tri = os.path.join(CASE, "constant", "triSurface")
    used = set()
    for g, prefixes, lv in GROUPS:
        prims = []
        for name, o in by_name.items():
            if name in SKIP:
                continue
            if any(name.startswith(p) for p in prefixes):
                prims.extend(o["prims"])
                used.add(name)
        if not prims:
            sys.exit("no primitives matched for group %s" % g)
        n = write_group_stl(os.path.join(tri, g + ".stl"), prims)
        print("  %-8s %3d prims  (level %d)" % (g + ".stl", n, lv))
    unused = set(by_name) - used - set(SKIP)
    if unused:
        sys.exit("obstacles not mapped to any patch: %s" % sorted(unused))

    # ---- dictionaries --------------------------------------------------
    open(os.path.join(CASE, "system", "blockMeshDict"), "w",
         newline="\n").write(blockmesh())
    open(os.path.join(CASE, "system", "snappyHexMeshDict"), "w",
         newline="\n").write(snappy())
    open(os.path.join(CASE, "system", "surfaceFeaturesDict"), "w",
         newline="\n").write(surface_features())
    for name, txt in (("U", f_u()), ("p", f_p()), ("k", f_k()),
                      ("epsilon", f_eps()), ("nut", f_nut())):
        open(os.path.join(CASE, "0", name), "w", newline="\n").write(txt)

    # ---- controlDict ---------------------------------------------------
    cd = os.path.join(CASE, "system", "controlDict")
    txt = open(cd).read()
    if "startFrom" in txt:
        txt = txt.replace("startFrom       latestTime", "startFrom       startTime")
    open(cd, "w", newline="\n").write(txt)

    print("\ncase     : %s" % CASE)
    print("domain   : x %g..%g  y %g..%g  z %g..%g   (%dx%dx%d @ 4 m)"
          % (X0, X1, Y0, Y1, Z0, Z1, NX, NY, NZ))
    print("Ustar    : %.4f m/s   k_ref %.5f   eps_ref %.6f"
          % (USTAR, K_REF, EPS_REF))
    print("NEXT: bash scripts/v4/mesh_v4.sh")


if __name__ == "__main__":
    main()
