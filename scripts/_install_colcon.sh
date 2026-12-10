#!/bin/bash
set +u
V=~/.venv-colcon
if [ ! -x "$V/bin/colcon" ]; then
  python3 -m venv --system-site-packages "$V" || exit 1
  "$V/bin/python" -m pip install --quiet --upgrade pip 2>&1 | tail -2
  "$V/bin/python" -m pip install --quiet colcon-common-extensions 2>&1 | tail -5
fi
echo "=== colcon ==="
$V/bin/colcon version-check 2>/dev/null || $V/bin/colcon --help >/dev/null 2>&1 && echo "colcon OK"
$V/bin/colcon list --help >/dev/null 2>&1 && echo "colcon runnable"
