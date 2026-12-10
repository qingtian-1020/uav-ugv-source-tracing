#!/bin/bash
set +u
export GIT_TERMINAL_PROMPT=0
P="/home/cdb/uav_dog_plume/third_party/gaden/gaden_common/third_party/gaden_core"
cd "$P" || exit 1
R='-c url.https://github.com/.insteadOf=git@github.com:'
echo "=== sync + update compute ==="
git $R submodule sync -- third_party/compute
git $R submodule update --init --force -- third_party/compute
echo "exit=$?"
echo
echo "=== result ==="
ls -A third_party/compute | wc -l
test -f third_party/compute/CMakeLists.txt && echo "CMakeLists OK" || echo "CMakeLists STILL MISSING"
