#!/usr/bin/env python3
"""离线自检：占路者停靠不动时的绕行节奏（两段式）。

不起仿真、不起 ROS 节点，只把 PlatformNav._replan_around 拿出来，配一个
"永远规划失败"的假 grid 跑排队循环，检查四件事：
  1. 快速段：0.6 s 间隔连试 PARKED_REPLAN_TRIES 次，秒级拿到结论
  2. 慢速段：之后**不放弃**，按 PARKED_RETRY_S 继续重试
  3. 换一个占路者（who 变化）时计数清零，不会在起跑线上被判死
  4. urgent=False（执行期动态障碍）保持原节奏：gap=REPLAN_GAP_S、上限 12 次

跑法：
  source /opt/ros/jazzy/setup.bash
  PYTHONPATH=$HOME/uav_dog_plume/ros2_ws/src/click_nav_v8 \
      python3 selftest_parked_failfast.py
"""
import sys
import time
from concurrent.futures import ThreadPoolExecutor

try:                                    # 正常路径：作为包导入（模块里有相对导入）
    from click_nav_v8.click_nav_node import PlatformNav as Node
except ImportError:                     # 兜底：PYTHONPATH 直接指到内层目录
    from click_nav_node import PlatformNav as Node

FAILS = []


def check(name, cond, detail=""):
    print(f"  {'OK  ' if cond else 'FAIL'} {name}{('  ' + detail) if detail else ''}")
    if not cond:
        FAILS.append(name)


class _Log:
    def warning(self, *a, **k):
        pass

    def info(self, *a, **k):
        pass

    def error(self, *a, **k):
        pass


class _Grid:
    """永远规划失败的 A*：模拟"走廊被封死、这条线走不通"。"""

    def __init__(self, reason="无可行航路"):
        self.reason = reason
        self.calls = 0

    def plan(self, *a, **k):
        self.calls += 1
        raise RuntimeError(self.reason)


class Fake:
    def __init__(self, grid):
        self._replan = {"at": 0.0, "future": None, "tries": 0,
                        "attempts": 0, "who": "", "why": ""}
        self.REPLAN_GAP_S = Node.REPLAN_GAP_S
        self.REPLAN_FORCE_GAP_S = Node.REPLAN_FORCE_GAP_S
        self.PARKED_REPLAN_TRIES = Node.PARKED_REPLAN_TRIES
        self.PARKED_RETRY_S = Node.PARKED_RETRY_S
        self.task = {"id": "t1", "path": [[0.0, -4.0, 0.04]], "target": [-3.5, 9.0, 6.0]}
        self.pose = (0.0, -4.0, 0.04, 0.0)
        self.kind = "uav"
        self.grid = grid
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.log = _Log()

    def get_logger(self):
        return self.log

    def others_as_obstacles(self):
        return []

    def record(self, *a, **k):
        pass

    def _plan_start(self):
        return list(self.pose[:3]), [0.0, -4.0, 1.6], [[0.0, -4.0, 1.6]]

    def publish_path(self):
        pass

    def _make_follower(self, path, now):
        return None

    class reservations:  # noqa: N801  （失败用例里用不到）
        @staticmethod
        def replace(*a, **k):
            return []


def run_queue_loop(f, who, urgent, budget_s):
    """模拟 tick 的排队分支，返回 (耗时, 最终 _replan)。

    时间轴用「大偏移 + 墙钟」：节点里 now 是 time.monotonic()，起点远大于 0，
    所以 st["at"]=0.0 表示"立刻可以试一次"；假时钟从 0 开始会让第一条判据
    反而"还没到时间"，测不出真实节奏。
    """
    t0 = time.monotonic()
    base = 1000.0
    while time.monotonic() - t0 < budget_s:
        now = base + (time.monotonic() - t0)
        if Node._replan_around(f, who, now, urgent=urgent):
            break
        time.sleep(0.02)
    return time.monotonic() - t0, f._replan


def main():
    print("[1] 快速段：0.6 s 间隔连试 3 次就停下（秒级拿到结论）")
    g = _Grid()
    f = Fake(g)
    took, st = run_queue_loop(f, "uav1", True, budget_s=2.5)
    check("2.5 s 内只试了 PARKED_REPLAN_TRIES 次",
          g.calls == f.PARKED_REPLAN_TRIES, f"实际 {g.calls} 次 / {took:.2f} s")
    check("结论原因已记录", bool(st["why"]), repr(st["why"]))

    print("[2] 慢速段：不放弃，按 PARKED_RETRY_S 继续重试")
    g2 = _Grid()
    f = Fake(g2)
    f.PARKED_RETRY_S = 0.8          # 压短便于测节奏（线上是 10 s）
    took, st = run_queue_loop(f, "uav1", True, budget_s=3.0)
    check("超过快速段次数后仍在重试", g2.calls > f.PARKED_REPLAN_TRIES,
          f"共 {g2.calls} 次 / {took:.2f} s")
    check("慢速段间隔符合 PARKED_RETRY_S",
          g2.calls <= 3 + int(took / f.PARKED_RETRY_S) + 1,
          f"{g2.calls} 次 / {took:.2f} s")

    print("[3] 换一个占路者：计数器清零，重新给 3 次快速机会")
    g3 = _Grid("起点: 被占用")
    f = Fake(g3)
    run_queue_loop(f, "uav1", True, budget_s=1.5)
    before = g3.calls
    run_queue_loop(f, "uav2", True, budget_s=1.5)
    check("换 who 后重新尝试", g3.calls > before,
          f"grid 调用 {before} → {g3.calls} 次")

    print("[4] 执行期动态障碍（urgent=False）：保持原节奏")
    g4 = _Grid()
    f = Fake(g4)
    took, st = run_queue_loop(f, "uav1", False, budget_s=1.0)
    check("非 urgent 在 1 s 内最多试 1 次（gap=2 s）", g4.calls <= 1, f"{g4.calls} 次")
    check("非 urgent 不受 PARKED_REPLAN_TRIES 限制",
          st["attempts"] <= 1 and st["tries"] == 0, f"attempts={st['attempts']}")

    print()
    if FAILS:
        print(f"失败项 {len(FAILS)}：{FAILS}")
        return 1
    print("全部通过（7 条判据）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
