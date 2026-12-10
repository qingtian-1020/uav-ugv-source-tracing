#!/bin/bash
# Recursively initialise every nested git submodule under third_party/gaden,
# rewriting the upstream SSH URLs to HTTPS first.
set +u
export GIT_TERMINAL_PROMPT=0

GADEN=$HOME/uav_dog_plume/third_party/gaden
R='-c url.https://github.com/.insteadOf=git@github.com:'

echo "=== 1. what DDA looks like ==="
ls -A "$GADEN/gaden_common/third_party/gaden_core/third_party/DDA" 2>&1
echo "--- DDA/.gitmodules ---"
cat "$GADEN/gaden_common/third_party/gaden_core/third_party/DDA/.gitmodules" 2>&1
echo "--- DDA/third_party ---"
ls -A "$GADEN/gaden_common/third_party/gaden_core/third_party/DDA/third_party" 2>&1

echo
echo "=== 2. recursive init from the GADEN root (pass 1) ==="
cd "$GADEN" || exit 1
git $R submodule sync --recursive >/dev/null 2>&1
git $R submodule update --init --recursive 2>&1 | tail -30

echo
echo "=== 3. recursive init again (catches newly revealed nesting) ==="
git $R submodule update --init --recursive 2>&1 | tail -20

echo
echo "=== 4. verify glm ==="
GLM=$GADEN/gaden_common/third_party/gaden_core/third_party/DDA/third_party/glm
if [ -f "$GLM/glm/common.hpp" ]; then
    echo "glm/common.hpp OK"
else
    echo "glm STILL MISSING"
    ls -A "$GLM" 2>&1
fi

echo
echo "=== 5. full submodule status (uninitialised entries start with '-') ==="
git submodule status --recursive 2>&1 | grep -c "^-" 
echo "^ number of still-uninitialised submodules"
