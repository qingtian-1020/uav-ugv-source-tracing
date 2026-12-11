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

## 2. 两步跑起来

```bash
git clone https://github.com/qingtian-1020/uav-ugv-source-tracing.git
cd uav-ugv-source-tracing

# ① 编 GADEN（10 个包）—— 算法内核 gaden_core 已随仓库分发，不需联网再取
source /opt/ros/jazzy/setup.bash
cd gaden_ws && colcon build --symlink-install && cd ..

# ② 编本工程（9 个包）
cd ros2_ws && colcon build --symlink-install && cd ..
```

> **clone 到别的目录时，必须设 `UAV_DOG_BASE`。**
> 代码里有 7 个文件、11 处兜底默认值写的是 `os.path.expanduser("~/uav_dog_plume")`，
> 而本仓库目录名是 `uav-ugv-source-tracing` —— 两者不一致时，launch 会去一个
> **不存在**的目录找 world / 模型 / 羽流。在仓库根目录执行一次：
>
> ```bash
> echo "export UAV_DOG_BASE=$PWD" >> ~/.bashrc && export UAV_DOG_BASE=$PWD
> ```
>
> 读这个变量的地方：`click_nav_sim.launch.py`（5 处，含 RViz 的 mesh 路径注入）、
> `world_prep.py`、`world_buildings.py`、`plume_viz.py`、`plume_bringup/launch/` 三个 launch。
> 若旧机器上还留着另一份同名仓库，不设它就会**静默借用旧仓库**，日志一切正常 —— 非常难查。

> **gaden_core 是什么**：GADEN 的扩散算法内核（MAPIRlab 论文里那套烟丝/丝状体模型的 C++ 实现，
> GPL-3.0），不是第三方溯源算法。`gaden_common/CMakeLists.txt` 第 12 行 `add_subdirectory` 直接引用它，
> 缺了它 `gaden_player` / `gaden_environment` / `gaden_preprocessing` 全编不出来，`/odor_value` 也就不存在。
> 所以它连源码带 `LICENSE` 原文一起进了仓库（`third_party/gaden/gaden_common/third_party/gaden_core/`），
> 4 个嵌套子模块（DDA / compute / yaml-cpp / glm）也已去掉 `.git` 指针、按普通文件入仓。
> **clone 完直接编，全程不需要联网。**
>
> `scripts/fetch_gaden_core.sh` 仍保留，只在想换内核版本时用（按锁定 commit `1a20e35` 重取，
> 会自动改写子模块地址；检测到目录已有内容则跳过）。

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
third_party/gaden/    GADEN 仿真外壳（LGPL-3.0），已打两处 patch，可直接 colcon build
  └ gaden_common/third_party/gaden_core/  扩散算法内核（GPL-3.0），随仓分发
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
| `third_party/gaden/` | LGPL-3.0 | 上游 [MAPIRlab/gaden](https://github.com/MAPIRlab/gaden) @ `ccb02e9`；`gaden_gui` 已注释（它会联网拉 imgui） |
| └ `gaden_common/third_party/gaden_core/` | **GPL-3.0** | 上游 [MAPIRlab/gaden_core](https://github.com/MAPIRlab/gaden_core) @ `1a20e35`，扩散算法内核 |
| └ `gaden_core/third_party/{DDA,compute,yaml-cpp,libbsc}` | 各自许可证 | 原文就在各目录的 `LICENSE*`（yaml-cpp MIT / compute BSL-1.0 / glm MIT 等） |
| `third_party/olfaction_msgs/` | GPL-3.0 | 上游 [MAPIRlab/olfaction_msgs](https://github.com/MAPIRlab/olfaction_msgs) @ `ros2` 分支，4 个 msg |
| 其余自有代码（`ros2_ws` / `gaden_projects` / `worlds` / `models` / `cfd` / `scripts`） | 作者保留权利 | 未声明开源许可证，不得再分发 |

**许可证边界，三条要说清：**

1. **本工程代码不会被 GPL 传染**：本工程节点与 GADEN 只通过 ROS 2 话题/服务交互，
   各自独立进程，属于文件级聚合，不静态链接。
2. **GADEN 编出来的二进制是 GPL-3.0**：`gaden_common` 把 `gaden_core` 作为源码 `add_subdirectory` 并链接，
   所以 `gaden_player` 等可执行文件整体按 GPL-3.0 分发。要把编译好的镜像/二进制给别人，
   必须附带对应源码 —— 源码就在本仓，符合要求。
3. **只 clone 本仓、不分发**：内部研究和赛事演示不需要额外动作，保留 `LICENSE` 原文即可。

## 7. 已知问题

以下是**当前确实存在的边界**（设计取舍，不是待修 bug）：

- **狗在 Gazebo 里始终 trot**，对角腿必然卸载，所以「静止」的判据是
  *至少三足 ≥ 6 N*（`FOOT_LOAD_MIN_FEET = 3`），不是四足全载荷。
  用上游的四足判据会站死（实测 135 s 只转 133°）。
- **仿真专用适配，已刻意保留**：`SUPPORT_TIMEOUT_S = 8.0`、`SETTLE_TIMEOUT_S = 8.0`、
  狗 `yaw_speed = 0.18` rad/s。上游面向真机，这三处是 Sim-to-Real 的保守化处理；
  实测两个超时出口零触发。
- **`DEVIATION_LIMIT = 0.60` 只在离终点 1.0 m 以外生效**（`deviation_guard_applies()`）。
  理论上严重绕偏会被中止；v4 / v8 各 4 次掉头实测均未触发，先按原值保留。
- **空闲约 3 分钟狗会自己躺倒**（roll ≈ 3.13 rad），之后目标一律 409 拒绝。
  用 `_tests/dog_uturn/reset_all.sh`（v4）/ `reset_all_v8.sh`（v8）就地复位（gz `set_pose`），
  不需要重启场景。

**已修复、不要再当作已知问题**：

| 旧问题 | 现状 |
|---|---|
| 狗 180° 掉头倾角 28°–44° 翻倒 | 三足载荷判据 + 1.2 s 速度窗口。v4 / v8 各 4/4 成功（61.5/69.7/67.0/79.5 s 与 65.6/55.6/72.9/61.0 s），倾角峰值 4.2–13.7°，连续超 17° 为 0 s |
| 空壳建筑室内误标 free | `map_connect.py`（腐蚀→从外部种子泛洪→膨胀回填）。v4 / v8 两图均已启用，A 楼南墙 6 m 门洞能被泛洪走进去，室内保持 free |
| `DEVIATION_LIMIT 0.60` 偏紧导致中止 | 见上：两场景 4/4 实测零触发 |

## 8. 复现验证（clean-room）

在**全新用户账号**（HOME 与开发机完全无关、无任何本地缓存）下，从本仓重新 clone、
重新编译，用来证明系统不依赖作者本机的残留状态。实测结果：

| 检查 | 结果 |
|---|---|
| 被测提交 / 跟踪文件数 | `98ac55a` / 4266 |
| 软链 118 个：绝对路径 / 断链 | 0 / 0 |
| GADEN `config.yaml` 引用的障碍 + 风场 | 20 条，缺失 0 |
| `gaden_ws` 构建 | 10 包，0 失败 |
| `ros2_ws` 构建 | 9 包，0 失败 |
| 场景启动 + 网关 | `/` HTTP 200，`/api/registry` 返回 b2 / uav1 / uav2 与 v4 地图 |

> `98ac55a` 是那次 clone 的 HEAD。它之后的提交只动了文档与注释，没动代码或资源，
> 因此这组结论对当前 HEAD 同样成立；重跑时把 HEAD 换成你 clone 到的提交即可。

> 边界说明：`/opt/ros/jazzy`、`/usr/bin/gz` 与 apt 包是机器级共享的，这次没有验证
> 「全新系统」——只验证了「全新用户 + 全新 clone」。二者不是一回事。

欢迎提 Issue。
