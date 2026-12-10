"""Smoke test for the handoff sampler: walk downwind from each source."""
import sys
sys.path.insert(0, "/home/cdb/uav_dog_plume/handoff_v8")
from plume_sampler import PlumeField, SPECIES, SOURCE_POS, REAL_NAME

f = PlumeField("/home/cdb/uav_dog_plume/handoff_v8/plume")

print("== 沿主导风方向 (1,1)/sqrt2 每 5 m 取样，z=1.5 m ==")
for s in SPECIES:
    x0, y0, _ = SOURCE_POS[s]
    z = 1.5 if s != "nh3" else 4.5
    row = []
    for d in range(0, 45, 5):
        x = x0 + d * 0.7071
        y = y0 + d * 0.7071
        if x >= 100 or y >= 100:
            break
        row.append("%2dm:%7.1f" % (d, f.conc(s, x, y, z)))
    print(" %-4s " % REAL_NAME[s] + "  ".join(row))

print()
print("== 障碍物屏蔽测试（源点本身 vs 墙内点）==")
for s in SPECIES:
    x, y, z = SOURCE_POS[s]
    print("  %-4s 源点 %.1f ppm, free=%s" % (REAL_NAME[s], f.conc(s, x, y, z), f.is_free(x, y, z)))
# 联合车间内部隔断 x=29.7 附近，y=30
print("  墙点 (29.7, 30.0, 1.5) free=%s conc=%.1f"
      % (f.is_free(29.7, 30.0, 1.5), f.conc("h2s", 29.7, 30.0, 1.5)))
# 场地外
print("  场外 (150, 50, 1.5) conc=%.1f" % f.conc("h2s", 150, 50, 1.5))

print()
print("== 三源总和 & 传感器模型 ==")
print("  total(24.5,25.5,1.0) = %.1f ppm" % f.total(24.5, 25.5, 1.0))
print("  total(60,60,1.0)     = %.1f ppm" % f.total(60, 60, 1.0))
import numpy as np
rng = np.random.default_rng(0)
vals = [f.meas("h2s", 26.0, 26.0, 1.0, noise=0.05, lod=0.1, rng=rng) for _ in range(5)]
print("  5 % 噪声 + 0.1 ppm 检测限 5 次读数: " + " ".join("%.1f" % v for v in vals))
try:
    from scipy.ndimage import gaussian_filter
except Exception:
    pass

print()
print("== 帧间差异（准稳态检查）==")
for s in SPECIES:
    m = []
    for fr in range(f.n_frames(s)):
        c = f._get(s, fr)
        m.append(float(c.max()))
    print("  %-4s 峰值 %.0f / %.0f / %.0f / %.0f ppm，波动 %.1f%%"
          % (REAL_NAME[s], *m, 100 * (max(m) - min(m)) / max(m)))
