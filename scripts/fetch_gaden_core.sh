#!/bin/bash
# ---------------------------------------------------------------------------
# 拉取 gaden_core —— GADEN 的扩散算法内核，GPL-3.0，不随仓库分发。
#
# 为什么单独取：gaden_core 实现的是 MAPIRlab 论文里的烟丝扩散模型，GPL-3.0
# 强著佐权，本仓库不把它作为文件分发。其余 GADEN 代码（LGPL-3.0）已在
# third_party/gaden 里，直接 clone 就有。
#
# 为什么必须跑：gaden_common/CMakeLists.txt:12 是
#     add_subdirectory(third_party/gaden_core)
# 缺了它 gaden_common configure 直接失败，连带 gaden_player / gaden_environment /
# gaden_filament_simulator / gaden_preprocessing 全编不出来 —— 也就是没有
# /odor_value 服务、没有羽流。
#
# 用法：
#     bash scripts/fetch_gaden_core.sh
#
# 网络不通时（GitHub 在国内经常 TLS 中断）三选一：
#     ① 开代理再跑：      export https_proxy=http://127.0.0.1:7890
#     ② 换镜像/镜像站：   GADEN_CORE_URL=https://<mirror>/gaden_core.git bash scripts/fetch_gaden_core.sh
#     ③ 从能上网的机器上 clone 好，整目录拷到：
#        third_party/gaden/gaden_common/third_party/gaden_core
#        （本脚本会检测到并直接跳过）
#
# 体积：约 60 M（本体 23 M + DDA 25 M + yaml-cpp 6 M + compute 4 M + libbsc 1.5 M）
# 环境变量：
#     GADEN_CORE_URL      覆盖仓库地址（默认 GitHub 官方）
#     GADEN_CORE_PIN      覆盖锁定 commit
#     GADEN_FETCH_TIMEOUT 单次尝试超时秒数（默认 90）
# ---------------------------------------------------------------------------
set +u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT/third_party/gaden/gaden_common/third_party/gaden_core"
PIN="${GADEN_CORE_PIN:-1a20e35cd5f174ae9675a2ae3c796137a05c4ee5}"
URL="${GADEN_CORE_URL:-https://github.com/MAPIRlab/gaden_core.git}"
TMO="${GADEN_FETCH_TIMEOUT:-90}"

say() { printf '\n=== %s ===\n' "$1"; }

# ---------- 已经取过就跳过 ----------
if [ -f "$DEST/CMakeLists.txt" ] && [ -d "$DEST/include" ]; then
    say "gaden_core 已存在，跳过"
    echo "路径: $DEST"
    echo "重装: rm -rf \"$DEST\" && bash scripts/fetch_gaden_core.sh"
    exit 0
fi

command -v git >/dev/null 2>&1 || { echo "!! 没装 git"; exit 1; }

say "环境"
echo "仓库: $URL"
echo "commit: $PIN"
echo "目标: $DEST"
echo "超时: ${TMO}s/次，最多 3 次"
if [ -n "${https_proxy:-}${HTTPS_PROXY:-}${http_proxy:-}${HTTP_PROXY:-}" ]; then
    echo "代理: 已设置（${https_proxy:-${HTTPS_PROXY:-${http_proxy:-$HTTP_PROXY}}}）"
else
    echo "代理: 未设置（直连 GitHub，国内可能中断）"
fi

# ---------- 1. clone 本体 ----------
say "1/3 克隆 gaden_core @ ${PIN:0:7}"
mkdir -p "$(dirname "$DEST")"
rm -rf "$DEST"

ok=0
for i in 1 2 3; do
    echo "--- 第 $i 次尝试（上限 ${TMO}s）---"
    if timeout "$TMO" git -c http.version=HTTP/1.1 clone "$URL" "$DEST"; then
        ok=1; break
    fi
    rm -rf "$DEST"
    echo "失败。"
    [ "$i" -lt 3 ] && { echo "3 s 后重试"; sleep 3; }
done

if [ "$ok" != "1" ]; then
    cat <<EOF

!! 克隆失败（3 次都没成功）。

三条出路，任选一条：
  ① 开代理再跑
       export https_proxy=http://127.0.0.1:7890
       bash scripts/fetch_gaden_core.sh
  ② 换镜像地址
       GADEN_CORE_URL=https://<你的镜像>/gaden_core.git bash scripts/fetch_gaden_core.sh
  ③ 在能上网的机器上手动取，然后整目录拷到：
       $DEST
     并确认它有 CMakeLists.txt / include/ / src/ / third_party/{DDA,yaml-cpp,compute,libbsc}

注意：不装这个，gaden_common 及下游 5 个包编不出来，/odor_value 不存在。
EOF
    exit 1
fi

# ---------- 2. 切到锁定 commit ----------
say "2/3 切到锁定 commit"
git -C "$DEST" checkout -q "$PIN" || { echo "!! 切不到 $PIN"; exit 1; }
echo "HEAD = $(git -C "$DEST" rev-parse HEAD)"

# ---------- 3. 子模块：git@ -> https://，再递归拉 ----------
say "3/3 拉取 4 个嵌套子模块"
if [ -f "$DEST/.gitmodules" ]; then
    sed -i 's|git@github\.com:|https://github.com/|g' "$DEST/.gitmodules"
    git -C "$DEST" submodule sync --recursive >/dev/null
    timeout $((TMO * 4)) git -C "$DEST" submodule update --init --recursive || {
        echo "!! 子模块拉取失败，重跑本脚本（已 clone 的本体会复用）"; exit 1; }
else
    echo "(没有 .gitmodules，跳过)"
fi

# ---------- 验收 ----------
say "验收"
fail=0
for p in CMakeLists.txt include src \
         third_party/DDA third_party/yaml-cpp third_party/compute third_party/libbsc; do
    if [ -e "$DEST/$p" ]; then echo "OK   $p"; else echo "缺!! $p"; fail=1; fi
done

if [ "$fail" = "0" ]; then
    cat <<'EOF'

gaden_core 就绪。下一步：
    cd gaden_ws && colcon build --symlink-install

本目录已写进 .gitignore，git status 不会显示它，也不会被误提交。
EOF
else
    echo "!! 有缺项，见上"
    exit 1
fi
