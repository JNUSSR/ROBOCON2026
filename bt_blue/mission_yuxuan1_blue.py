#!/usr/bin/env python3
"""R2 预选赛 ① 脚本（蓝方）"""

from bt.r2_actions import *
from bt.kfs_planner import KFSPlanner
from bt.r2_behavior_tree import _shared


def 执行任务序列():
    print("=" * 60)
    print("  🔵 蓝方预选赛 ① — 梅林收集 R2")
    print(f"  开始时间: {_ts()}")
    print("=" * 60)
    急停(); 等待秒(0.5); 攀爬(0); 等待秒(2.0)

    layout = _shared.get("kfs_layout")
    if layout is None:
        print(f"\n[{_ts()}] ❌ 未收到 KFS 布局数据！请先触发 QR 扫描。")
        急停(); return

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
        print(f"\n[{_ts()}] ❌ 路径规划失败！"); 急停(); return

    print(f"\n[{_ts()}] 📋 共 {len(actions)} 条动作:")
    for i, a in enumerate(actions):
        print(f"  {i+1}. [{a['type']}] {a['desc']}")
    print(f"\n[{_ts()}] ▶ 开始执行...")
    for i, action in enumerate(actions):
        print(f"\n  [{_ts()}] 步骤 {i+1}/{len(actions)}: {action['desc']}")
        _execute_action(action)

    攀爬(0); 等待秒(2.0); 急停()
    print("\n" + "=" * 60)
    print(f"  ✅ 蓝方预选赛 ① 完成! {_ts()}")
    print("=" * 60)
