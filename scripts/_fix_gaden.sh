#!/bin/bash
# Fix GADEN nested submodules (all upstream URLs are SSH; rewrite to HTTPS)
set +u
export GIT_TERMINAL_PROMPT=0
R='-c url.https://github.com/.insteadOf=git@github.com:'

GC="$HOME/uav_dog_plume/third_party/gaden/gaden_common/third_party"

echo "=== 1. gaden_gui: restore working tree ==="
cd "$GC/gaden_gui" || { echo "NO gaden_gui"; exit 1; }
git reset --hard HEAD 2>&1 | tail -3
echo "files now: $(ls | wc -l)"

echo
echo "=== 2. gaden_gui: nested submodules ==="
git $R submodule sync --recursive >/dev/null 2>&1
git $R submodule update --init --recursive 2>&1 | tail -15

echo
echo "=== 3. gaden_core: nested submodules ==="
cd "$GC/gaden_core" || { echo "NO gaden_core"; exit 1; }
git $R submodule sync --recursive >/dev/null 2>&1
git $R submodule update --init --recursive 2>&1 | tail -25

echo
echo "=== 4. verify ==="
echo "-- gaden_gui --"
ls "$GC/gaden_gui" | head -12
echo "-- gaden_gui/CMakeLists.txt --"
test -f "$GC/gaden_gui/CMakeLists.txt" && echo "PRESENT" || echo "MISSING"
echo "-- gaden_core/third_party --"
for d in DDA yaml-cpp compute libbsc; do
  printf '  %-10s ' "$d"
  if [ -f "$GC/gaden_core/third_party/$d/CMakeLists.txt" ]; then echo "OK"
  elif [ -d "$GC/gaden_core/third_party/$d" ]; then echo "DIR but no CMakeLists ($(ls "$GC/gaden_core/third_party/$d" | wc -l) entries)"
  else echo "ABSENT"; fi
done
echo "FIX_DONE"

