#!/bin/bash
set +u
export GIT_TERMINAL_PROMPT=0
LOG=/tmp/glm_fetch.log
: > "$LOG"

DDA=$HOME/uav_dog_plume/third_party/gaden/gaden_common/third_party/gaden_core/third_party/DDA
R='-c url.https://github.com/.insteadOf=git@github.com:'

{
  echo "=== cd $DDA ==="
  cd "$DDA" || { echo "cd failed"; exit 1; }

  echo "=== current remote of the glm submodule ==="
  git config --get submodule.third_party/glm.url

  echo "=== rewrite .gitmodules to https ==="
  git config --file .gitmodules submodule.third_party/glm.url https://github.com/g-truc/glm.git
  git $R submodule sync -- third_party/glm
  echo "after sync: $(git config --get submodule.third_party/glm.url)"

  echo "=== init glm ==="
  git $R submodule update --init --force -- third_party/glm
  echo "exit=$?"

  echo "=== result ==="
  ls -A third_party/glm | head -12
  if [ -f third_party/glm/glm/common.hpp ]; then
      echo "GLM_OK"
  else
      echo "GLM_STILL_EMPTY"
  fi
} >> "$LOG" 2>&1

echo "log written, tail:"
tail -25 "$LOG"
