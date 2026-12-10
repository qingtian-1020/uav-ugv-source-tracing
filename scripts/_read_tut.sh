#!/bin/bash
T=/opt/openfoam12/tutorials/incompressibleFluid/windAroundBuildings
echo "=== 0/U ==="; sed -n '1,80p' $T/0/U
echo "=== 0/p ==="; sed -n '1,60p' $T/0/p
echo "=== constant/momentumTransport ==="; cat $T/constant/momentumTransport 2>/dev/null
echo "=== controlDict ==="; cat $T/system/controlDict
echo "=== surfaceFeaturesDict ==="; cat $T/system/surfaceFeaturesDict
echo "=== fvSchemes ==="; cat $T/system/fvSchemes
echo "=== fvSolution ==="; cat $T/system/fvSolution
