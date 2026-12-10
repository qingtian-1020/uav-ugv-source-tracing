#!/bin/bash
set +u
GC="/home/cdb/uav_dog_plume/third_party/gaden/gaden_common/third_party/gaden_core/third_party"
echo "=== nested submodule check ==="
for d in DDA compute libbsc yaml-cpp; do
  p="$GC/$d"
  if [ ! -d "$p" ]; then
    echo "$d : ABSENT"
    continue
  fi
  n=$(ls -A "$p" 2>/dev/null | wc -l)
  if [ -f "$p/CMakeLists.txt" ]; then
    echo "$d : OK entries=$n"
  else
    echo "$d : MISSING_CMakeLists entries=$n"
  fi
done
echo
echo "=== gaden_gui check ==="
GUI="/home/cdb/uav_dog_plume/third_party/gaden/gaden_common/third_party/gaden_gui"
if [ -f "$GUI/CMakeLists.txt" ]; then echo "gaden_gui : OK"; else echo "gaden_gui : MISSING"; fi
echo "entries=$(ls -A "$GUI" | wc -l)"
