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
# 用法：  bash scripts/fetch_gaden_core.sh
# 前置：  能访问 github.com。不需要 SSH key（脚本会把 .gitmodules 里的
#         git@github.com: 改写成 https://github.com/，4 个嵌套子模块同理）。
# 体积：  约 60 M（本体 23 M + DDA 25 M + yaml-cpp 6 M + compute 4 M + libbsc 1.5 M）
# ---------------------------------------------------------------------------
set +u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT/third_party/gaden/gaden_common/third_party/gaden_core"
PIN="1a20e35cd5f174ae9675a2ae3c796137a05c4ee5"
URL="https://github.com/MAPIRlab/gaden_core.git"

say() { printf '\n=== %s ===\n' "$1"; }

# ---------- 已经取过就跳过 ----------
if [ -f "$DEST/CMakeLists.txt" ] && [ -d "$DEST/include" ]; then
    say "gaden_core 已存在，跳过"
    echo "路径: $DEST"
    echo "如需重装: rm -rf \"$DEST\" && bash scripts/fetch_gaden_core.sh"
    exit 0
fi

command -v git >/dev/null 2>&1 || { echo "!! 没装 git"; exit 1; }

# ---------- 1. clone 本体（带重试，GitHub 偶发握手超时）----------
say "1/3 克隆 gaden_core @ ${PIN:0:7}"
mkdir -p "$(dirname "$DEST")"
rm -rf "$DEST"

ok=0
for i in 1 2 3; do
    echo "--- 第 $i 次尝试 ---"
    if timeout 300 git clone "$URL" "$DEST"; then ok=1; break; fi
    rm -rf "$DEST"
    echo "失败，3 s 后重试"
    sleep 3
done
[ "$ok" = "1" ] || { echo "!! 克隆失败。检查能否访问 github.com，或改用代理后重试"; exit 1; }

# ---------- 2. 切到锁定 commit ----------
say "2/3 切到锁定 commit"
git -C "$DEST" checkout -q "$PIN" || { echo "!! 切不到 $PIN"; exit 1; }
echo "HEAD = $(git -C "$DEST" rev-parse HEAD)"

# ---------- 3. 子模块：git@ -> https://，再递归拉 ----------
say "3/3 拉取 4 个嵌套子模块"
if [ -f "$DEST/.gitmodules" ]; then
    sed -i 's|git@github\.com:|https://github.com/|g' "$DEST/.gitmodules"
    git -C "$DEST" submodule sync --recursive >/dev/null
    git -C "$DEST" submodule update --init --recursive || {
        echo "!! 子模块拉取失败"; exit 1; }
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

注意：本目录已写进 .gitignore，git status 不会显示它，也不会被误提交。
EOF
else
    echo "!! 有缺项，见上"
    exit 1
fi
