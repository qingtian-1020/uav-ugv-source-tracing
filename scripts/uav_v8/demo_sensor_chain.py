#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""demo_sensor_chain.py -- 直接在数值上展示传感器模型五级链条。
不走 ROS，只调 sensor_model.py，用来回答"数学模型到底加没加、加了什么"。
"""
import sys

sys.path.insert(0, "/home/cdb/uav_dog_plume/ros2_ws/src/plume_bringup")
from plume_bringup.sensor_model import (ST_BELOW_LOD, ST_OK, ST_SATURATED,  # noqa: E402
                                        GasSensorModel, make_species_config)

NAMES = {ST_OK: "OK", ST_BELOW_LOD: "BELOW_LOD", ST_SATURATED: "SATURATED"}


def run(sp, c_true, n=14, t_on=0.0):
    cfg = make_species_config(sp, "ec")
    m = GasSensorModel(cfg, seed=7)
    print("--- %s  真值 %.1f ppm  (tau_rise=%.2fs  tau_fall=%.2fs  lod=%.2f  "
          "range=%.0f)" % (sp, c_true, cfg.tau_rise, cfg.tau_fall, cfg.lod,
                           cfg.range_max))
    print("   t(s)   量测ppm   状态        c3(无噪)")
    for i in range(n):
        t = 0.2 * (i + 1)
        c = 0.0 if t < t_on else c_true
        r = m.update(t, c, (10.0, 20.0, 2.0))
        print("  %5.1f  %8.3f   %-10s  %8.3f"
              % (t, r.ppm, NAMES.get(r.status, r.status), r.clean_ppm))
    print()


if __name__ == "__main__":
    # 1) 先 2s 零浓度再阶跃到 80 ppm：看滞后爬升 + 噪声抖动（不会饱和）
    #    注意模型首帧会把 y 直接对齐到 c1，所以必须先给 0 才能看到上升沿。
    run("H2S", 80.0, n=36, t_on=2.0)
    print("  ^ t=2.0s 阶跃到 80ppm：y 按 tau_rise=4.34s 指数爬升（约 6s 到 63%），"
          "不是瞬间到位；\n    读数围绕 y 抖动 = OU 噪声。这就是滞后的可视形态。\n")
    # 2) 饱和：真值 300 ppm，量程只有 100
    run("H2S", 300.0, n=12)
    print("  ^ 量测被钉在 100.000（量程上限），状态 SATURATED\n")
    # 3) 下降沿：先 80 再掉到 0，用 tau_fall
    run("H2S", 0.0, n=12, t_on=99.0)
    print("  ^ 全程 0 -> BELOW_LOD，量测硬置 0（所以真值为 0 处 gas_meas "
          "看起来和 gas_ppm 一样，这不是 bug）\n")
