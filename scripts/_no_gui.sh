#!/bin/bash
# Disable the GADEN GUI module.  Upstream CMakeLists.txt literally says:
#   # Optional! You can comment out this line to disable compilation of the
#   # gaden_gui executable
#   include(cmake/gui.cmake)
# gaden_gui pulls ament_imgui through FetchContent (a network git clone), which
# hangs on this machine, and the GUI is not needed for headless simulation.
set +u

GC=$HOME/uav_dog_plume/third_party/gaden/gaden_common
CM=$GC/CMakeLists.txt

echo "=== where does ament_imgui come from? ==="
grep -n "FetchContent\|GIT_REPOSITORY\|ament_imgui" "$GC/third_party/gaden_gui/CMakeLists.txt" 2>/dev/null

echo
echo "=== does anything else depend on gaden_gui? ==="
grep -rn "gaden_gui" "$HOME/uav_dog_plume/gaden_ws/src"/*/package.xml \
                       "$HOME/uav_dog_plume/gaden_ws/src"/*/CMakeLists.txt 2>/dev/null

echo
echo "=== patching $CM ==="
if grep -q "^include(cmake/gui.cmake)" "$CM"; then
    sed -i 's|^include(cmake/gui.cmake)|# include(cmake/gui.cmake)   # disabled: gaden_gui fetches ament_imgui over the network at configure time|' "$CM"
    echo "patched"
else
    echo "already patched (or pattern not found):"
fi
grep -n "gui.cmake" "$CM"

echo
echo "=== clearing stale FetchContent downloads ==="
rm -rf "$HOME/uav_dog_plume/gaden_ws/build/gaden_common/_deps/ament_imgui-subbuild" \
       "$HOME/uav_dog_plume/gaden_ws/build/gaden_common/_deps/ament_imgui-src" \
       "$HOME/uav_dog_plume/gaden_ws/build/gaden_common/_deps/ament_imgui-build" 2>/dev/null
echo "done"

echo
echo "=== removing the broken build dirs so colcon starts clean ==="
rm -rf "$HOME/uav_dog_plume/gaden_ws/build/gaden_common"
echo "done"
