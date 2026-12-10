#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gen_case_v8.py  --  build the OpenFOAM-12 case for chemical_plant_v8.world

Input   : worlds/v8_geometry.json   (produced by _work/v8/parse_world.py)
Output  : cfd/site_100m_v8/         (STL + all dictionaries)

WHY A NEW CASE INSTEAD OF EDITING site_100m
    site_100m was built from the v5/v6 layout: 40x30 workshop at y = 10..40,
    building C at x 55..80, tanks T1/T2 only, 1 m walls.  The v8 world moves
    the workshop to y = 18.5..51.5, adds the 13.8 m north buffer hall, the
    whole pilot plant (24x18 at x 58..82), the utility station, 8 containers
    and 5 tanks (T1..T5, r = 2.4 m) behind a 1.2 m bund.  Re-using the old
    mesh would silently analyse the wrong plant.

GEOMETRY -> OBSTACLE GROUPS
    Ninety-one collision primitives are merged into seven STL solids, one per
    boundary patch, so the field files stay short and the same STLs can be fed
    to GADEN's voxeliser without a second geometry source.

    Doors are NOT punched by hand: the world models them as separate lintels
    spanning z = 3..7 m above the opening, so the 3 m door gaps survive in the
    STL as real openings.

DOMAIN / WIND
    Dominant wind is SW: v = (2.83, 2.83, 0) m/s -> 4.0 m/s at 45 deg.  The
    domain is axis aligned, so BOTH the west (x = -30) and south (y = -30)
    faces are inlets carrying the same ABL profile along flowDir (1,1,0), and
    the east / north faces are pressure outlets.  This is the standard way to
    get a 45 deg approach flow without rotating the mesh (a rotated mesh would
    misalign the axis-aligned buildings with the grid and blow up cell counts).
"""
import json
import math
import os
import shutil
import sys

BASE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GEOM = os.path.join(BASE, "worlds", "v8_geometry.json")
CASE = os.path.join(BASE, "cfd", "site_100m_v8")

# ---------------------------------------------------------------- domain ----
X0, X1 = -30.0, 130.0
Y0, Y1 = -30.0, 130.0
Z0, Z1 = 0.0, 48.0
NX, NY, NZ = 40, 40, 12          # dx = 4.0 m, dz = 4.0 m

UREF = 4.0                        # == |(2.83, 2.83, 0)| of the world <wind>
ZREF = 10.0
Z0_ROUGH = 0.02
KAPPA = 0.4
CMU = 0.09
USTAR = KAPPA * UREF / math.log(ZREF / Z0_ROUGH)
K_REF = USTAR ** 2 / math.sqrt(CMU)
EPS_REF = USTAR ** 3 / (KAPPA * (ZREF + Z0_ROUGH))
UCOMP = UREF / math.sqrt(2.0)

PATCHES = ["prod_bldg", "pilot_bldg", "util_bldg", "containers",
           "dike", "tanks", "fences"]
PATCH_RE = '"(' + "|".join(PATCHES) + ')"'

GROUPS = [
    ("prod_bldg",  ("prod_",),                      3),
    ("pilot_bldg", ("pilot_",),                     3),
    ("util_bldg",  ("util_",),                      2),
    ("containers", ("container_",),                 2),
    ("dike",       ("dike_",),                      2),
    ("tanks",      ("tank_",),                      2),
    ("fences",     ("fence_", "gate_"),             2),
]
SKIP = ("ground",)                 # ground = blockMesh bottom patch


# ------------------------------------------------------------- STL utils ----
def _tri(out, a, b, c, n):
    """emit one triangle, flipping winding if it disagrees with the normal"""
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
    out = ["solid %s" % os.path.basename(path).split(".")[0]]
    for p in prims:
        if p["kind"] == "cylinder":
            cyl_solid(out, p["c"], p["size"])
        else:
            box_solid(out, p["c"], p["size"])
    out.append("endsolid %s" % os.path.basename(path).split(".")[0])
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(out) + "\n")
    return len(out)


# ---------------------------------------------------------------- dicts -----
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

BLOCKMESH = HDR % ("dictionary", "blockMeshDict") + """
scale   1;

// Axis-aligned box around the 100 x 100 m site, 30 m of fetch on the windward
// side (x = -30, y = -30) and 30 m of wake on the lee side (x = 130, y = 130).
// Height 48 m = 6.7 x the tallest structure (7.2 m roof) - deep enough that the
// top boundary does not squeeze the recirculation over the workshop.
vertices
(
    (-30 -30   0)   // 0  SW bottom  (inletW + inletS)
    (130 -30   0)   // 1  SE bottom
    (130 130   0)   // 2  NE bottom  (outletE + outletN)
    (-30 130   0)   // 3  NW bottom
    (-30 -30  48)   // 4  SW top
    (130 -30  48)   // 5  SE top
    (130 130  48)   // 6  NE top
    (-30 130  48)   // 7  NW top
);

blocks
(
    // 4 m base cell: level 1 = 2 m, level 2 = 1 m (the GADEN sampling grid),
    // level 3 = 0.5 m (one wall thickness, enough cells across a 3 m door).
    hex (0 1 2 3 4 5 6 7) (%d %d %d) simpleGrading (1 1 1)
);

edges
(
);

// Dominant wind is SW: flow direction (1,1,0)/sqrt(2) = 4 m/s.
// The domain is axis aligned, so the west AND south faces are both inlets
// and the east + north faces are the pressure outlets.
boundary
(
    inletW
    {
        type patch;
        faces
        (
            (0 4 7 3)
        );
    }

    inletS
    {
        type patch;
        faces
        (
            (0 1 5 4)
        );
    }

    outletE
    {
        type patch;
        faces
        (
            (1 2 6 5)
        );
    }

    outletN
    {
        type patch;
        faces
        (
            (3 7 6 2)
        );
    }

    ground
    {
        type wall;
        faces
        (
            (0 3 2 1)
        );
    }

    top
    {
        type symmetryPlane;
        faces
        (
            (4 5 6 7)
        );
    }
);

mergePatchPairs
(
);

// ************************************************************************* //
""" % (NX, NY, NZ)

SNAPPY = HDR % ("dictionary", "snappyHexMeshDict") + """
castellatedMesh true;
snap            true;
addLayers       false;      // wall functions (y+ ~ 1e4) - no layer needed

// ---------------------------------------------------------------------------
// Every STL below is generated by scripts/v8/gen_case_v8.py from the SAME
// collision primitives that Gazebo uses, so the CFD obstacles and the GADEN
// voxeliser can never disagree about where a wall is.
// ---------------------------------------------------------------------------
geometry
{
%(geometry)s
    // refinement volumes
    boxAll  { type searchableBox; min (-30 -30  0); max (130 130 48); }
    boxSite { type searchableBox; min ( -5  -5  0); max (105 105 22); }
}

castellatedMeshControls
{
    maxLocalCells       1500000;
    maxGlobalCells      3000000;   // hard ceiling: prevents runaway refinement
    minRefinementCells  10;
    maxLoadUnbalance    0.10;
    nCellsBetweenLevels 3;

    // sharp-edge capture: door jambs, wall corners, tank rims, bund edges
    features
    (
%(features)s
    );

    // level (surfaceLevel gapLevel).  Base cell 4 m -> level 3 = 0.50 m.
    // The external walls are 0.50 m and the partitions 0.30 m; at 0.50 m the
    // castellated wall is one cell thick, which snaps without perforating it.
    refinementSurfaces
    {
%(surfaces)s
    }

    refinementRegions
    {
        boxAll  { mode inside; level 1; }   // 2.0 m - whole domain
        boxSite { mode inside; level 2; }   // 1.0 m - the GADEN sampling grid
    }

    resolveFeatureAngle 30;
    locationInMesh (5.3 5.3 2.1);   // free air SW of the workshop, inside fence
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
"""

SURFACE_FEATURES = HDR % ("dictionary", "surfaceFeaturesDict") + """
surfaces
(
%(surfaces)s
);

#includeEtc "caseDicts/surface/surfaceFeaturesDict.cfg"

// ************************************************************************* //
"""

CONTROL = HDR % ("dictionary", "controlDict") + """
application     foamRun;

solver          incompressibleFluid;

// ABL inlet BCs (atmBoundaryLayerInletVelocity/K/Epsilon) and
// nutkAtmRoughWallFunction live in this library, not in the base solver.
libs            ("libatmosphericModels.so");

startFrom       startTime;
startTime       0;
stopAt          endTime;
endTime         2500;
deltaT          1;
writeControl    timeStep;
writeInterval   250;
purgeWrite      3;
writeFormat     binary;
writePrecision  6;
writeCompression off;
timeFormat      general;
timePrecision   6;
runTimeModifiable true;

functions
{
    #includeFunc residuals(p,U,k,epsilon)
}

// ************************************************************************* //
"""

FVSOLUTION = HDR % ("dictionary", "fvSolution") + """
solvers
{
    p
    {
        solver          GAMG;
        smoother        GaussSeidel;
        tolerance       1e-7;
        relTol          0.05;
    }

    "(U|k|epsilon)"
    {
        solver          smoothSolver;
        smoother        symGaussSeidel;
        tolerance       1e-7;
        relTol          0.1;
    }
}

SIMPLE
{
    nNonOrthogonalCorrectors 1;
    consistent      yes;

    residualControl
    {
        p               1e-4;
        U               1e-4;
        "(k|epsilon)"   1e-4;
    }

    pRefCell        0;
    pRefValue       0;
}

relaxationFactors
{
    fields
    {
        p               0.3;
    }
    equations
    {
        U               0.7;
        "(k|epsilon).*" 0.7;
    }
}

// ************************************************************************* //
"""

FVSCHEMES = HDR % ("dictionary", "fvSchemes") + """
ddtSchemes
{
    default         steadyState;
}

gradSchemes
{
    default         Gauss linear;
    limited         cellLimited Gauss linear 1;
    grad(U)         $limited;
    grad(k)         $limited;
    grad(epsilon)   $limited;
}

divSchemes
{
    default         none;
    div(phi,U)      bounded Gauss linearUpwind limited;
    turbulence      bounded Gauss limitedLinear 1;
    div(phi,k)      $turbulence;
    div(phi,epsilon) $turbulence;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}

laplacianSchemes
{
    default         Gauss linear corrected;
}

interpolationSchemes
{
    default         linear;
}

snGradSchemes
{
    default         corrected;
}

wallDist
{
    method meshWave;
}

// ************************************************************************* //
"""

DECOMPOSE = HDR % ("dictionary", "decomposeParDict") + """
numberOfSubdomains 6;

method          scotch;

// ************************************************************************* //
"""

MOMENTUM = HDR % ("dictionary", "momentumTransport") + """
simulationType RAS;

RAS
{
    // kEpsilon, not kOmegaSST: OpenFOAM-12 only ships atmBoundaryLayerInletK /
    // atmBoundaryLayerInletEpsilon, and at y+ ~ 1e4 both models sit fully in
    // the wall-function regime anyway.
    model           kEpsilon;
    turbulence      on;
    printCoeffs     on;
}

// ************************************************************************* //
"""


def field_U():
    return HDR % ("volVectorField", "U") + """
dimensions      [0 1 -1 0 0 0 0];

internalField   uniform (%(u).4f %(u).4f 0);

boundaryField
{
    // SW wind: both west and south faces carry the same log-law profile.
    // atmBoundaryLayerInletVelocity is derived from inletOutlet, so it also
    // lets local recirculation leave the domain instead of injecting mass.
    inletW
    {
        type            atmBoundaryLayerInletVelocity;
        flowDir         (1 1 0);
        zDir            (0 0 1);
        Uref            %(uref).1f;
        Zref            %(zref).1f;
        z0              uniform %(z0).2f;
        zGround         uniform 0;
        value           uniform (%(u).4f %(u).4f 0);
    }

    inletS
    {
        type            atmBoundaryLayerInletVelocity;
        flowDir         (1 1 0);
        zDir            (0 0 1);
        Uref            %(uref).1f;
        Zref            %(zref).1f;
        z0              uniform %(z0).2f;
        zGround         uniform 0;
        value           uniform (%(u).4f %(u).4f 0);
    }

    outletE { type pressureInletOutletVelocity; value uniform (0 0 0); }
    outletN { type pressureInletOutletVelocity; value uniform (0 0 0); }

    ground  { type noSlip; }

    %(patchre)s { type noSlip; }

    #includeEtc "caseDicts/setConstraintTypes"
}

// ************************************************************************* //
""" % dict(u=UCOMP, uref=UREF, zref=ZREF, z0=Z0_ROUGH, patchre=PATCH_RE)


def field_scalar(name, dims, ktype, value):
    return HDR % ("volScalarField", name) + """
dimensions      %(dims)s;

internalField   uniform %(val).5g;

boundaryField
{
    inletW
    {
        type            %(ktype)s;
        flowDir         (1 1 0);
        zDir            (0 0 1);
        Uref            %(uref).1f;
        Zref            %(zref).1f;
        z0              uniform %(z0).2f;
        zGround         uniform 0;
        value           uniform %(val).5g;
    }

    inletS
    {
        type            %(ktype)s;
        flowDir         (1 1 0);
        zDir            (0 0 1);
        Uref            %(uref).1f;
        Zref            %(zref).1f;
        z0              uniform %(z0).2f;
        zGround         uniform 0;
        value           uniform %(val).5g;
    }

    outletE { type inletOutlet; inletValue uniform %(val).5g; value uniform %(val).5g; }
    outletN { type inletOutlet; inletValue uniform %(val).5g; value uniform %(val).5g; }

    ground  { type %(wall)s; value uniform %(val).5g; }

    %(patchre)s { type %(wall)s; value uniform %(val).5g; }

    #includeEtc "caseDicts/setConstraintTypes"
}

// ************************************************************************* //
""" % dict(dims=dims, ktype=ktype, val=value, uref=UREF, zref=ZREF,
           z0=Z0_ROUGH, wall=("kqRWallFunction" if name == "k" else "epsilonWallFunction"),
           patchre=PATCH_RE)


FIELD_P = HDR % ("volScalarField", "p") + """
dimensions      [0 2 -2 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inletW  { type zeroGradient; }
    inletS  { type zeroGradient; }

    outletE { type totalPressure; p0 uniform 0; value uniform 0; }
    outletN { type totalPressure; p0 uniform 0; value uniform 0; }

    ground  { type zeroGradient; }

    %(patchre)s { type zeroGradient; }

    #includeEtc "caseDicts/setConstraintTypes"
}

// ************************************************************************* //
""" % dict(patchre=PATCH_RE)

FIELD_NUT = HDR % ("volScalarField", "nut") + """
dimensions      [0 2 -1 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inletW  { type calculated; value uniform 0; }
    inletS  { type calculated; value uniform 0; }
    outletE { type calculated; value uniform 0; }
    outletN { type calculated; value uniform 0; }

    // roughness length z0 must be identical here, in the inlet profiles and in
    // zGround, otherwise the ABL is not in equilibrium along the fetch.
    ground
    {
        type            nutkAtmRoughWallFunction;
        z0              uniform %(z0).2f;
        value           uniform 0;
    }

    %(patchre)s { type nutkWallFunction; value uniform 0; }

    #includeEtc "caseDicts/setConstraintTypes"
}

// ************************************************************************* //
""" % dict(z0=Z0_ROUGH, patchre=PATCH_RE)


# ------------------------------------------------------------------ main ----
def main():
    if not os.path.exists(GEOM):
        sys.exit("missing %s - run parse_world.py first" % GEOM)
    with open(GEOM) as f:
        geom = json.load(f)

    groups = {g: [] for g, _, _ in GROUPS}
    levels = {}
    skipped = []
    for name, pats, lvl in GROUPS:
        for m in geom["obstacles"]:
            if m["name"].startswith(SKIP):
                continue
            if any(m["name"].startswith(p) for p in pats):
                groups[name].extend(m["prims"])
                levels[name] = lvl
    for m in geom["obstacles"]:
        if m["name"].startswith(SKIP):
            skipped.append(m["name"])
            continue
        if not any(m["name"].startswith(p) for _, p, _ in GROUPS):
            sys.exit("unclassified obstacle: %s" % m["name"])

    tri = os.path.join(CASE, "constant", "triSurface")
    for d in [tri, os.path.join(CASE, "system"), os.path.join(CASE, "0"),
              os.path.join(CASE, "constant")]:
        if os.path.isdir(d) and d == tri:
            shutil.rmtree(d)
        os.makedirs(d, exist_ok=True)

    print("group          #prim  bbox x / y / z")
    gstat = []
    for g, _, _ in GROUPS:
        prims = groups[g]
        xs = [p["c"][0] - p["size"][0] / 2 for p in prims] + \
             [p["c"][0] + p["size"][0] / 2 for p in prims]
        ys = [p["c"][1] - p["size"][1] / 2 for p in prims] + \
             [p["c"][1] + p["size"][1] / 2 for p in prims]
        zs = [p["c"][2] - p["size"][2] / 2 for p in prims] + \
             [p["c"][2] + p["size"][2] / 2 for p in prims]
        write_group_stl(os.path.join(tri, g + ".stl"), prims)
        gstat.append((g, len(prims), min(xs), max(xs), min(ys), max(ys),
                      min(zs), max(zs)))
        print("%-14s %-6d [%6.2f %6.2f] [%6.2f %6.2f] [%5.2f %5.2f]"
              % (g, len(prims), min(xs), max(xs), min(ys), max(ys),
                 min(zs), max(zs)))
    print("\nskipped (ground handled by blockMesh bottom patch): %s"
          % ", ".join(skipped))

    geometry = "\n".join('    %-12s { type triSurfaceMesh; file "%s.stl"; }'
                         % (g, g) for g, _, _ in GROUPS)
    features = "\n".join('        { file "%s.eMesh"; level %d; }'
                         % (g, levels[g]) for g, _, _ in GROUPS)
    surfaces = "\n".join('        %-12s { level (%d %d); patchInfo { type wall; } }'
                         % (g, levels[g], levels[g]) for g, _, _ in GROUPS)
    surf_list = "\n".join('    "%s.stl"' % g for g, _, _ in GROUPS)

    files = {
        "system/blockMeshDict": BLOCKMESH,
        "system/snappyHexMeshDict": SNAPPY % dict(geometry=geometry,
                                                  features=features,
                                                  surfaces=surfaces),
        "system/surfaceFeaturesDict": SURFACE_FEATURES % dict(surfaces=surf_list),
        "system/controlDict": CONTROL,
        "system/fvSchemes": FVSCHEMES,
        "system/fvSolution": FVSOLUTION,
        "system/decomposeParDict": DECOMPOSE,
        "constant/momentumTransport": MOMENTUM,
        "0/U": field_U(),
        "0/p": FIELD_P,
        "0/k": field_scalar("k", "[0 2 -2 0 0 0 0]",
                            "atmBoundaryLayerInletK", K_REF),
        "0/epsilon": field_scalar("epsilon", "[0 2 -3 0 0 0 0]",
                                  "atmBoundaryLayerInletEpsilon", EPS_REF),
        "0/nut": FIELD_NUT,
    }
    for rel, txt in files.items():
        with open(os.path.join(CASE, rel), "w", newline="\n") as f:
            f.write(txt)

    # physicalProperties is unchanged from site_100m (nu = 1.5e-05)
    src = os.path.join(BASE, "cfd", "site_100m", "constant", "physicalProperties")
    if os.path.exists(src):
        shutil.copyfile(src, os.path.join(CASE, "constant", "physicalProperties"))
    else:
        sys.exit("missing %s" % src)

    open(os.path.join(CASE, "site_100m_v8.foam"), "w").close()

    print("\ncase      : %s" % CASE)
    print("domain    : x [%g %g]  y [%g %g]  z [%g %g]  base %g m (%dx%dx%d)"
          % (X0, X1, Y0, Y1, Z0, Z1, (X1 - X0) / NX, NX, NY, NZ))
    print("wind      : SW  Uref %.1f m/s @ %.1f m  ->  u* = %.4f  k = %.4f  eps = %.5f"
          % (UREF, ZREF, USTAR, K_REF, EPS_REF))
    print("inlet U   : (%.4f, %.4f, 0) = %.2f m/s" % (UCOMP, UCOMP, UREF))


if __name__ == "__main__":
    main()
