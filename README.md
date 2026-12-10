# 无人机 + 机器狗 气体泄漏溯源仿真（uav-ugv source tracing）

化工厂气体泄漏场景下的异构机器人协同溯源仿真：**Unitree Go2 机器狗 + 2× PX4 x500 无人机**
在同一 Gazebo 世界里点击导航、采样气体、并在 RViz 同屏显示羽流。

- 场景：`100 m × 80 m`（v4，单源 NH3）/ `100 m × 100 m`（v8，三源 H2S/NH3/SO2）
- 气体：OpenFOAM 算风场 → GADEN 拉格朗日烟丝模型预计算 → 运行时 `/odor_value` 服务按点查询
- 导航：上游 `hxsdds/click_navigation` 的点击导航 + 航路预约（`fleet.py`）多机并发
- 可视化：RViz 15 图层（建筑 / 羽流 / 三平台模型 / 传感器标记 / 定位指示）

---

## 1. 环境要求

| 项 | 版本 |
|---|---|
| Ubuntu | 24.04 |
| ROS 2 | Jazzy |
| Gazebo | Harmonic（gz-sim 8） |
| Python | 3.12（系统自带） |
| 显卡 | 需要 OpenGL。WSL2 下必须走 Mesa d3d12 才能吃到 NVIDIA（见 §5） |

`colcon` 若不在系统里，用一个独立 venv 装即可（不污染系统 Python）：

```bash
python3 -m venv ~/.venv-colcon && ~/.venv-colcon/bin/pip install colcon-common-extensions
export PATH=$HOME/.venv-colcon/bin:$PATH
```

## 2. 三步跑起来

```bash
git clone https://github.com/qingtian-1020/uav-ugv-source-tracing.git
cd uav-ugv-source-tracing

# ① 取扩散算法内核（GPL-3.0，不随仓库分发，约 60 M）
bash scripts/fetch_gaden_core.sh

# ② 编 GADEN（10 个包）
source /opt/ros/jazzy/setup.bash
cd gaden_ws && colcon build --symlink-install && cd ..

# ③ 编本工程（9 个包）
cd ros2_ws && colcon build --symlink-install && cd ..
```

> **① 卡住怎么办**：GitHub 在国内经常 TLS 中断。三条出路，任选一条——
> `export https_proxy=http://127.0.0.1:7890` 后重跑；
> 或 `GADEN_CORE_URL=https://<镜像>/gaden_core.git bash scripts/fetch_gaden_core.sh`；
> 或在能上网的机器上 clone 好，把整个目录拷到
> `third_party/gaden/gaden_common/third_party/gaden_core`。
> 脚本检测到已有内容会直接跳过。
>
> **不装它会怎样**：`gaden_common` 的 `add_subdirectory` 失败，连带
> `gaden_player` / `gaden_environment` / `gaden_filament_simulator` /
> `gaden_preprocessing` 全编不出来，`/odor_value` 不存在，也就没有羽流。

## 3. 启动

```bash
source /opt/ros/jazzy/setup.bash
source gaden_ws/install/setup.bash
source ros2_ws/install/setup.bash

# v4：100×80 m 单源 NH3（默认）
ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4

# v8：100×100 m 三源
ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v8

# 只跑 RViz、不开 Gazebo 窗口（省 GPU）
ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4 headless:=true
```

网页操作台：<http://localhost:8765>（狗 8766 / 无人机 8767、8768）。

常用 launch 参数：`scene`（v4/v8）、`headless`、`rviz`、`gas`、`sensors`、`buildings`、`plume`。

### 自检与停机

```bash
bash _tests/health_check.sh   # 17 项链路体检：显卡/窗口/话题频率/网关/气体/日志
bash _tests/stop_all.sh       # 停机，逐 pattern 核对残留与端口
```

## 4. 目录

```
ros2_ws/src/          本工程 9 个 ROS 2 包（click_nav_v8 / plume_bringup / plume_panel / ...）
gaden_ws/src/         10 个软链，指向 third_party/gaden 与 third_party/olfaction_msgs
third_party/gaden/    GADEN 源码（LGPL-3.0），已打两处 patch，可直接 colcon build
worlds/               v4 / v8 的 SDF 世界 + 几何 json（只保留这两套）
models/               Go2（两套腿）与 x500_base 模型
gaden_projects/       预计算羽流：353 帧 @ 2 s，gaden_player 播的就是它
cfd/                  风场 CSV（gaden_preprocessing 的输入）+ 网格化字典
_deps/px4_runtime/    PX4 运行时二进制，直接用，不需要编 PX4
_tests/               运维与自检脚本
scripts/              构建 / 数据处理 / 发布打包
```

## 5. WSL2 显卡

WSL2 的 NVIDIA 3D 加速走 **Mesa d3d12**，不显式指定就会静默落到 llvmpipe 软渲染
（画面能出、但慢，且 `gpu_lidar` 不出帧）。launch 已内置选择逻辑：

```bash
GZ_GL_MODE=auto       # 默认：有 /dev/dxg 就走 NVIDIA d3d12
GZ_GL_MODE=llvmpipe   # GPU 被占或驱动异常时保命
```

验证：`glxinfo -B | grep -E "Device|Accelerated"` 应显示
`D3D12 (NVIDIA ...)` + `Accelerated: yes`。

## 6. 许可证

本仓库按目录分区，**不是单一许可证**：

| 目录 | 许可证 | 说明 |
|---|---|---|
| `third_party/gaden/` | LGPL-3.0 | 上游 [MAPIRlab/gaden](https://github.com/MAPIRlab/gaden) @ `ccb02e9` |
| `third_party/olfaction_msgs/` | GPL-3.0（见其 `package.xml`） | 上游 [MAPIRlab/olfaction_msgs](https://github.com/MAPIRlab/olfaction_msgs) @ `ros2` 分支 |
| gaden_core（**不在仓库内**） | GPL-3.0 | 由 `scripts/fetch_gaden_core.sh` 按 commit `1a20e35` 现取 |
| 其余自有代码 | 作者保留权利 | 未声明开源许可证 |

GADEN 与本工程之间只通过 ROS 服务/话题调用（独立进程），不做静态链接。

## 7. 已知问题

- 机器狗 180° 原地掉头时倾角峰值可达 28°–44°，会翻倒；翻倒后无法自救，只能重启。
- 部分空壳建筑内部在静态地图里被标为 free，无人机会飞进去自锁。
- `DEVIATION_LIMIT 0.60` 偏紧，跨栏航段可能中途中止。

欢迎提 Issue。
