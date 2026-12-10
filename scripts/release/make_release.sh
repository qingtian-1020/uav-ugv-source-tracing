#!/bin/bash
# scripts/release/make_release.sh —— 打包 GitHub Release 附件
#
# 为什么需要这个脚本：这套项目里有三类东西**不该进 git 历史**，但团队确实要：
#   1) 气体扩散的时间序列（706 帧 .vti，721 M）—— 生成物，单帧无源码价值
#   2) OpenFOAM 算例本体（1.09 G）—— 可由 wind_*.csv + world 重算，只有改风场才需要
#   3) PX4 运行时二进制（151 M）—— 可自己编（scripts/s20_px4_build.sh）
# 它们走 Release 附件：下载一次、解压即用，且不会让只想看代码的人 clone 2 G。
#
# 用法：
#   bash scripts/release/make_release.sh              # 全部
#   bash scripts/release/make_release.sh paraview     # 只打气体扩散
#   bash scripts/release/make_release.sh cfd px4
#
# 产出：$BASE/release/*.tar.gz + SHA256SUMS
set +u

BASE=${UAV_DOG_BASE:-$HOME/uav_dog_plume}
OUT=${RELEASE_DIR:-$BASE/release}
WANT="${*:-paraview cfd px4}"
mkdir -p "$OUT"

# vti / 算例都是二进制，gzip -9 只多花时间不省多少；用 -1 换速度
GZ="gzip -1"

sum() {
  local f="$1"
  if [ -f "$f" ]; then
    printf "  %-34s %7.1f M\n" "$(basename "$f")" \
      "$(awk -v s="$(stat -c %s "$f")" 'BEGIN{print s/1048576}')"
  fi
}

pack() {  # $1 = 目标名, $2.. = 源目录（必须在 $BASE 下）
  local name="$1"; shift
  local dst="$OUT/${name}.tar.gz"
  local miss=0
  for d in "$@"; do
    [ -e "$BASE/$d" ] || { echo "  !! 缺目录：$BASE/$d"; miss=1; }
  done
  [ "$miss" = 1 ] && return 1
  echo "-- 打包 $name（$*）"
  rm -f "$dst"
  ( cd "$BASE" && tar -I "$GZ" -cf "$dst" \
      --exclude='.git' --exclude='__pycache__' --exclude='*.pyc' "$@" )
  sum "$dst"
}

echo "===== Release 打包 ====="
echo "BASE=$BASE"
echo "OUT =$OUT"

for item in $WANT; do
  case "$item" in
    paraview)
      # 气体扩散结果：v4 353 帧 + v8 353 帧 + 两个 pvd 时间轴
      pack paraview paraview_v4 paraview_v8_full || exit 1
      ;;
    cfd)
      # OpenFOAM 算例：只在"重算 / 改风场"时需要
      pack cfd_cases cfd/site_v4 cfd/site_100m_v8 || exit 1
      ;;
    px4)
      # PX4 运行时：不想自己编的人直接用
      pack px4_sitl _deps/px4_runtime || exit 1
      ;;
    gaden_sims)
      # 可选：只想跑仿真、不想拉 582 M GADEN 子模块时，单独给 GADEN 预计算结果
      pack gaden_sims \
        gaden_projects/plant_v4/environment_configurations/config1/simulations \
        gaden_projects/plant_100m_v8/environment_configurations/config1/simulations || exit 1
      ;;
    *)
      echo "  !! 未知项：$item（可选 paraview cfd px4 gaden_sims）"
      ;;
  esac
done

echo
echo "-- 校验和 --"
( cd "$OUT" && sha256sum *.tar.gz > SHA256SUMS && cat SHA256SUMS )

echo
echo "===== 完成 ====="
ls -lh "$OUT"/*.tar.gz 2>/dev/null
echo
echo "下一步：GitHub 仓库 → Releases → Draft a new release → 上传 tar.gz 与 SHA256SUMS"
echo "团队侧用法："
echo "  tar -xzf paraview.tar.gz      # 解压到项目根，然后 paraview paraview_v8_full/plume_series.pvd"
echo "  tar -xzf cfd_cases.tar.gz     # 同上，覆盖 cfd/site_*"
echo "  tar -xzf px4_sitl.tar.gz      # 覆盖 _deps/px4_runtime"
