#!/usr/bin/env python3
"""
R2 预选赛 ① 脚本（红方）
==========================
武器夹取 → QR 扫描 → 梅林收集 R2

使用方式:
    1. 启动行为树:  python3 bt/r2_behavior_tree.py
    2. 运行本脚本:   python3 bt_red/mission_yuxuan1.py
"""

import time
from bt.r2_actions import *
from bt.kfs_planner import KFSPlanner
from bt.r2_behavior_tree import _shared


def 执行任务序列():
    print("=" * 60)
    print("  🔴 红方预选赛 ①")
    print(f"  开始时间: {_ts()}")
    print("=" * 60)

    # ══════════════════════════════════════════════
    #  阶段 1: 夹取武器头
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] ▶ 阶段 1: 夹取武器头")
    急停()
    等待秒(0.5)

    print(f"[{_ts()}] 前进 0.93m + 右移 0.065m ...")
    前进并平移(0.93, -0.065)
    time.sleep(1.0)
    急停()
    time.sleep(0.5)

    print(f"[{_ts()}] 夹紧 ...")
    夹爪(1)  # GRAB
    time.sleep(1)

    print(f"[{_ts()}] 举臂(DOCK) ...")
    夹爪(4)  # MOVE_TO_DOCK
    time.sleep(1)

    急停()
    print(f"[{_ts()}] ✅ 武器头夹取完成")

    # ══════════════════════════════════════════════
    #  阶段 1.5: 后退 + 旋转 → 启动 QR 扫描
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] 后退 0.5m + 旋转 180° ...")
    组合移动(-0.5, 0.0, -180.0)
    等待组合移动完成(-0.5, 0.0, -180.0)

    print(f"[{_ts()}] 📷 启动 QR 扫描...")
    import subprocess
    subprocess.run(
        ["bash", "-c",
         "source /opt/ros/humble/setup.bash && "
         "ros2 topic pub --once /r2/scan_qr std_msgs/msg/Empty"],
        timeout=5,
    )

    print(f"[{_ts()}] 等待 QR 识别 (最多 10s)...")
    for _ in range(20):  # 20 × 0.5s = 10s
        time.sleep(0.5)
        if _shared.get("kfs_layout") is not None:
            print(f"[{_ts()}] ✅ QR 数据已收到")
            break
    else:
        print(f"[{_ts()}] ⚠ QR 扫描超时，使用已有数据")

    # ══════════════════════════════════════════════
    #  阶段 2: 梅林收集 R2
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] ▶ 阶段 2: 梅林收集 R2")
    等待秒(1.0)
    攀爬(0)
    等待秒(2.0)

    layout = _shared.get("kfs_layout")
    if layout is None:
        print(f"\n[{_ts()}] ❌ 未收到 KFS 布局数据！请先触发 QR 扫描。")
        急停()
        return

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

    print(f"\n[{_ts()}] 📋 共 {len(actions)} 条动作:")
    for i, a in enumerate(actions):
        print(f"  {i+1}. [{a['type']}] {a['desc']}")

    print(f"\n[{_ts()}] ▶ 开始执行...")
    for i, action in enumerate(actions):
        print(f"\n  [{_ts()}] 步骤 {i+1}/{len(actions)}: {action['desc']}")
        _execute_action(action)

    # ══════════════════════════════════════════════
    #  完成
    # ══════════════════════════════════════════════
    攀爬(0)
    等待秒(2.0)
    急停()
    print("\n" + "=" * 60)
    print(f"  ✅ 红方预选赛 ① 完成! {_ts()}")
    print("=" * 60)
