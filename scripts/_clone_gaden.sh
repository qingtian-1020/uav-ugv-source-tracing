#!/bin/bash
cd ~/uav_dog_plume || exit 1
mkdir -p third_party
cd third_party || exit 1
if [ ! -d gaden ]; then
  git clone --depth 1 https://github.com/MAPIRlab/gaden.git gaden 2>&1 | tail -3
fi
echo "=== top level ==="
ls gaden
echo "=== packages (package.xml) ==="
find gaden -name package.xml | head -20
echo "=== source files by package ==="
for f in $(find gaden -name package.xml); do
  d=$(dirname "$f")
  echo "--- $d"
  find "$d" -name "*.cpp" -o -name "*.h" -o -name "*.hpp" | head -20
done
echo "=== config samples ==="
find gaden -name "*.yaml" | head -20
