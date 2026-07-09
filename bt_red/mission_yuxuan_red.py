#!/usr/bin/env python3
"""
R2 预选赛 ① 脚本（红方）
==========================
武器夹取 → QR 扫描 → 梅林收集 R2

使用方式:
    1. 启动行为树:  python3 bt/r2_behavior_tree.py
    2. 运行本脚本:   python3 bt_red/mission_yuxuan1.py
"""

import sys, time, subprocess, json
sys.path.insert(0, '/workspace')
from bt.r2_actions import *
from bt.kfs_planner import KFSPlanner
from bt.r2_behavior_tree import _shared


def 执行任务序列():
    print("=" * 60)
    print("  🔴 红方预选赛 ① （从梅林开始测试）")
    print(f"  开始时间: {_ts()}")
    print("=" * 60)

    # ══════════════════════════════════════════════
    #  阶段 3: 梅林收集 R2（硬编码布局）
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] ▶ 阶段 3: 梅林收集 R2")
    攀爬(0)
    等待秒(2.0)

    # ── 硬编码 KFS 布局（行4→1，value: -1=空 1=R1 2=R2 3=假）──
    QR_RAW = [[1,3,1],[1,2,1],[1,2,1],[1,2,1]]
    QR_MAP = {0: -1, 1: -1, 2: 1, 3: 2, 4: 3}
    layout = [[QR_MAP.get(v, -1) for v in row] for row in reversed(QR_RAW)]  # 翻转行序，row1→4

    # ── 交给 KFS 规划器 ──
    planner = KFSPlanner()
    blocks = {}
    for r in range(4):
        for c in range(3):
            val = layout[r][c]
            if val != 0:
                blocks[(r + 1, c + 1)] = val
    planner.set_blocks(blocks)
    planner.print_layout()

    actions = planner.plan_collect_2_r2()
    if actions is None:
        print(f"\n[{_ts()}] ❌ 路径规划失败！")
        急停()
        return

    print(f"\n[{_ts()}] 📋 规划成功，共 {len(actions)} 条动作:")
    for i, a in enumerate(actions):
        print(f"  {i+1}. [{a['type']}] {a['desc']}")

    print(f"\n[{_ts()}] ▶ 开始执行动作序列...")
    for i, action in enumerate(actions):
        print(f"\n  [{_ts()}] 步骤 {i+1}/{len(actions)}: {action['desc']}")
        _execute_action(action)

    # ══════════════════════════════════════════════
    #  完成
    # ══════════════════════════════════════════════
    攀爬(0)
    等待秒(1.0)
    急停()
    print("\n" + "=" * 60)
    print(f"  ✅ 红方预选赛 ① 完成! {_ts()}")
    print("=" * 60)
    # ══════════════════════════════════════════════
    #  对抗区（三区）九宫格 — 暂不测试，先注释
    # ══════════════════════════════════════════════
    # print("=" * 60)
    # print("  对抗区（三区）九宫格 直冲中层中心 启动")
    # print(f"  开始时间: {_ts()}")
    # print(f"  目标: 九宫格 row=2(中层) col=2(中心)")
    # print("=" * 60)
    # 急停()
    # print(f"\n[{_ts()}] 🦾 机械臂夹取姿态 (ARM_DRAW_KFS_20cm)")
    # 机械臂(1, 0)
    # print(f"\n[{_ts()}] 🏃 Step 1: 前进 2.3m")
    # 前进(2.3)
    # 等待前进完成(2.3)
    # print(f"\n[{_ts()}] 🏃 Step 2a: 左移 2.0m")
    # 左移并展开机械臂(2.0, 5, 0)
    # 等待前进完成(2.0)
    # print(f"\n[{_ts()}] 🏃 Step 2b: 左移 2.30m + 后退 0.45m")
    # 组合移动(-0.45, 2.30, 0.0)
    # 等待组合移动完成(-0.45, 2.30)
    # print(f"\n[{_ts()}] 🧭 Step 3: 到点校准")
    # 吸附墙()
    # 等待吸附完成()
    # print(f"\n[{_ts()}] 📦 Step 4: 左臂释放 KFS")
    # 机械臂(6, 1)
    # 急停()
    # print("\n" + "=" * 60)
    # print(f"  ✅ 对抗区任务完成! 结束时间: {_ts()}")
    # print("=" * 60)


if __name__ == "__main__":
    执行任务序列()
