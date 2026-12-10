#!/bin/bash
# Append a progress block to docs/README.md without rewriting the whole file.
set +u
R=$HOME/uav_dog_plume/docs/README.md
cp "$R" "$R.bak"

cat >> "$R" <<'EOF'

---

## 当前进度（2026-10-24，气体扩散部分已闭环）

原始需求是 5 个任务。经确认，**机器人与无人机部分（任务 4、5）不再推进**，
本次只把「气体扩散」这条链做到可运行、可复现、可出图。

| 任务 | 内容 | 状态 |
|---|---|---|
| 1 | OpenFOAM 风场（blockMesh + snappyHexMesh） | ✅ 完成，流量守恒比 1.000000 |
| 2 | Gazebo 世界文件（box/cylinder，含 collision） | ✅ 完成，可加载可生成 |
| 3 | GADEN 双气源扩散 | ✅ 完成，两源羽流均已验证 |
| 4 | B2 四足 + 气体传感器 | ⏸ 按指示暂停（plot 已能跑通，但不再投入） |
| 5 | M400/PX4 + ROS 2 话题与调优 | ⏸ 按指示暂停 |

### 一条命令跑完整条扩散链

```bash
bash ~/uav_dog_plume/scripts/run_dispersion.sh 300
```

产物：

```
~/uav_dog_plume/plume_export/
├── plume_<species>_<NNN>.npz    浓度场，(nz,nx,ny)=(30,100,100)，[z,x,y]，ppm
├── summary.csv                  每帧峰值 / 峰值位置 / >0.1ppm 格数
├── <species>_plan.png           俯视（对 z 取最大）
└── <species>_xz_*.png  _yz_*.png  纵剖面
```

### 实测关键数字

| 项目 | 数值 |
|---|---|
| GADEN 环境 | 100 × 100 × 30 格 @1 m = 300 000 单元 |
| 占据栅格 | Free 89.46% / Solid 3.38% / Outlet 7.16% |
| 风场 | 300 000 点，覆盖率 100% |
| 预处理 | 0.3 s |
| 纤维仿真（300 s 物理时间） | 68 s（室内重气）+ 8 s（高架轻气），各 566 帧 |
| 峰值内存 | 51 MB（远低于 16 GB 上限） |
| 甲苯羽流 | 罐顶 895 ppm，向东北约 20 m 衰减到 0.1 ppm |
| POCl₃ 羽流 | 峰值 5 021 ppm，充满车间后沿地面向西角堆积 |

### 必须知道的几个坑（详见 02_gaden_two_sources.md）

1. `filamentInitialSigma` / `filamentGrowthGamma` 单位是**厘米**，写成 0.30 会让浓度场恒为 0。
2. 源点落在 Solid 单元里，浓度同样恒为 0，且无任何报错。
3. 边界壳的远端面要向内缩 1 mm，否则东北两面标不上 Outlet，气体在角落无限堆积。
4. `scene1.yaml` 的 `to` 必须是最后一帧编号，`from` 要落在羽流成熟段，否则读到的是空场。
5. `gaden_player` 的可执行文件叫 `player`，且必须给 `playbackID`。
EOF

rm -f "$R.bak"
echo "appended; README now $(wc -l < "$R") lines"
