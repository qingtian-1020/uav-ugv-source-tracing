from glob import glob
import os

from setuptools import setup

package_name = "click_nav_v8"

# 地图候选（mapctl 产物）要随包安装到同样的相对路径：清单里的文件路径是
# "相对包根"的（maps/candidates/<scene>/<map_id>/known.bin），运行时 root=share，
# 缺了这段就找不到 known.bin / safety_guard.npz —— 而且现象是启动即报
# "文件不存在"，很容易被当成地图坏了。data_files 只能拷普通文件，
# 所以按 <scene>/<map_id> 两层展开成一条条目录项。
# maps/ 下现在既有文件也有 candidates/ 目录；data_files 只能拷普通文件，
# 把目录混进去会直接报 "not a regular file"，所以这里先过滤。
map_data = sorted(_p for _p in glob("maps/*") if os.path.isfile(_p))

candidate_data = []
for _scene_dir in sorted(glob("maps/candidates/*")):
    if not os.path.isdir(_scene_dir):
        continue
    for _map_dir in sorted(glob(_scene_dir + "/*")):
        if not os.path.isdir(_map_dir):
            continue
        candidate_data.append((
            "share/" + package_name + "/maps/candidates/"
            + os.path.basename(_scene_dir) + "/" + os.path.basename(_map_dir),
            sorted(glob(_map_dir + "/*"))))

setup(
    name=package_name,
    version="1.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "gui.html"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/maps", map_data),
        # RViz 三机可视化：URDF（RobotModel 用）与 rviz 配置
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ] + candidate_data,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="uav_dog_plume",
    maintainer_email="none@example.com",
    description="多平台点击导航（Go2 机器狗 + 双 x500 无人机），无 OS 文件锁，支持同时运动",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "click_nav_node = click_nav_v8.click_nav_node:main",
            "click_nav_gateway = click_nav_v8.gateway:main",
            "build_static_map = click_nav_v8.build_static_map:main",
            # 地图资产生命周期：build / adopt / verify / use / rollback / list / status
            "mapctl = click_nav_v8.mapctl:main",
            # RViz 可视化桥：odom -> TF、joint_states、静态地图、目标标记
            "visual_bridge = click_nav_v8.visual_bridge:main",
            # 传感器数学模型：气体（泵延迟/一阶/饱和/LOD/OU）+ 风速 + 里程计噪声
            "sensor_suite = click_nav_v8.sensor_suite:main",
            # 三维建筑：把 Gazebo 世界的静态几何搬进 RViz（Marker.CUBE/CYLINDER）
            "world_buildings = click_nav_v8.world_buildings:main",
            # 气体扩散场：三源烟羽逐层体素，RViz 里能看到云团扩散与脉动
            "plume_viz = click_nav_v8.plume_viz:main",
            # 激光建图：/b2/scan + /b2/points -> 2D 栅格 + 3D 体素，落盘到 ~/.ros
            "scan_mapper = click_nav_v8.scan_mapper:main",
            # 气体场矩阵校验：区分「不同图 / 同图 / 不同源 / 同源」
            "gas_matrix = click_nav_v8.gas_matrix:main",
            # 执行层替换：/uavN/cmd_vel + /uavN/enable -> PX4 offboard（保留 click_nav 原接口）
            "px4_offboard_bridge = click_nav_v8.px4_offboard_bridge:main",
            # 执行层替换：/b2/cmd_vel -> /control_input（ros2_control 版 Go2）
            "dog_cmd_adapter = click_nav_v8.dog_cmd_adapter:main",
            # 速度闭环层：/<p>/cmd_vel_raw + odom -> /<p>/cmd_vel（消掉开环跟踪误差）
            "velocity_trim = click_nav_v8.velocity_trim:main",
            # 采样点调度：/<p>/goal_pose -> 驻留 -> 落盘（溯源算法接这里）
            "sample_points = click_nav_v8.sample_points:main",
        ],
    },
)
