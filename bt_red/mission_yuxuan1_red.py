#!/usr/bin/env python3
"""
R2 预选赛 ① 脚本（红方）
==========================
武器夹取 → QR 扫描 → 梅林收集 R2

使用方式:
    1. 启动行为树:  python3 bt/r2_behavior_tree.py
    2. 运行本脚本:   python3 bt_red/mission_yuxuan1.py
"""

import sys, time, subprocess
sys.path.insert(0, '/workspace')
from bt.r2_actions import *
from bt.kfs_planner import KFSPlanner
from bt.r2_behavior_tree import _shared


# ── 梅林入口接近函数 ──
def 梅林入口_列1():
    """入口列1：少走1.2m"""
    print(f"[{_ts()}] 🚶 列1入口: 前进 0.95m + 左移 2.2m ...")
    前进并平移(0.75, 2.0)
    等待组合移动完成(0.75, 2.0)

def 梅林入口_列2():
    """入口列2：标准距离"""
    print(f"[{_ts()}] 🚶 列2入口: 前进 2.15m + 左移 2.2m ...")
    前进并平移(1.95, 2.0)
    等待组合移动完成(1.95, 2.0)

def 梅林入口_列3():
    """入口列3：多走1.2m"""
    print(f"[{_ts()}] 🚶 列3入口: 前进 3.35m + 左移 2.2m ...")
    前进并平移(3.15, 2.0)
    等待组合移动完成(3.15, 2.0)


def 执行任务序列():
    print("=" * 60)
    print("  🔴 红方预选赛 ①")
    print(f"  开始时间: {_ts()}")
    print("=" * 60)

    # ══════════════════════════════════════════════
    #  阶段 1: 夹取武器头
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] ▶ 阶段 1: 夹取武器头")

    print(f"[{_ts()}] 前进 0.93m + 右移 0.075m ...")
    前进并平移(0.92, -0.07)
    等待组合移动完成(0.92, -0.07)

    print(f"[{_ts()}] 下位机0速 ...")
    前进并平移(0.0, 0.0)

    print(f"[{_ts()}] 夹紧 ...")
    夹爪(1)
    print(f"[{_ts()}] ✅ 武器头夹取完成")

    # ══════════════════════════════════════════════
    #  阶段 2: QR 扫描 + 后退旋转（并行，相机预热 5s 并入移动时间）
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] ▶ 阶段 2: 后退 0.5m + 旋转 180° + QR 扫描")

    # 先线性位移，再旋转
    前进并平移(-0.5, -0.21)
    等待组合移动完成(-0.5, -0.21)

    旋转(-180.0)
    等待旋转完成(-180.0)

    print(f"[{_ts()}] 🔧 降低高度 ...")
    夹爪(5)  # CLAMPING_CMD_ADJUST — 降低高度到对接位

    # ── QR 扫描：等旋转完成 + 降低高度后再启动，确保角度正确 ──
    time.sleep(2.0)  # 等机构稳定
    print(f"[{_ts()}] 📷 启动 Berxel 相机...")
    cam_proc = subprocess.Popen(
        ["bash", "-c",
         "source /opt/ros/humble/setup.bash && "
         "source /workspace/cam_berxel/cam_berxel/install/setup.bash && "
         "ros2 run berxel_camera_ros2 berxel_camera_ros2 "
         "--ros-args "
         "--params-file /workspace/cam_berxel/cam_berxel/install/berxel_camera_ros2/share/berxel_camera_ros2/config/berxel_ihawk_100.yaml "
         "-r /color/image_raw:=/color/color_raw "
         "-r /depth/image_raw:=/depth/depth_raw"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(f"[{_ts()}] ⏳ 相机预热 5s ...")
    time.sleep(5.0)

    print(f"[{_ts()}] 📷 启动 QR 检测器...")
    qr_proc = subprocess.Popen(
        ["bash", "-c",
         "source /opt/ros/humble/setup.bash && "
         "source /workspace/R2_ws/install/setup.bash && "
         "cd /workspace && "
         "python3 cam_berxel/cam_berxel/src/cam/cam/qr_kfs_detector.py"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(f"[{_ts()}] 等待 QR 识别 (最多 30s)...")
    layout_str = ""
    start = time.monotonic()
    while time.monotonic() - start < 30.0:
        # 轮询文件，QR 检测器识别成功会写入 /tmp/kfs_layout.txt
        try:
            with open('/tmp/kfs_layout.txt', 'r') as f:
                data = f.read().strip()
            if data:
                layout_str = data
                print(f"[{_ts()}] ✅ QR 数据已收到: {layout_str}")
                break
        except FileNotFoundError:
            pass
        time.sleep(0.3)
    else:
        print(f"[{_ts()}] ⚠ QR 扫描超时")

    # ── 立即解析 + 规划路线，存入黑板 ──
    if layout_str:
        import json
        layout_str_clean = layout_str.strip()
        layout_grid = []
        if layout_str_clean.startswith('['):
            layout_grid = [[int(c) for c in row] for row in json.loads(layout_str_clean)]
            layout_grid.reverse()         # 行序翻转：JSON行4→1 变成 行1→4
        else:
            rows = layout_str_clean.split(';')
            rows.reverse()
            for row in rows:
                layout_grid.append([int(x.strip()) for x in row.split(',')])
        QR_MAP = {0: -1, 1: -1, 2: 1, 3: 2, 4: 3}
        layout_grid = [[QR_MAP.get(v, -1) for v in row] for row in layout_grid]

        planner = KFSPlanner()
        blocks = {}
        for r in range(4):
            for c in range(3):
                val = layout_grid[r][c]
                if val > 0:
                    blocks[(r + 1, c + 1)] = val
        planner.set_blocks(blocks)
        planner.print_layout()

        actions = planner.plan_collect_2_r2()
        if actions is None:
            print(f"[{_ts()}] ❌ 路径规划失败！")
        else:
            first_col = getattr(planner, 'first_col', 2)
            _shared["kfs_actions"] = actions
            _shared["kfs_first_col"] = first_col
            print(f"[{_ts()}] 📋 已规划 {len(actions)} 条动作，入口列={first_col}")

    # 清理：杀掉相机和 QR 进程
    for p in [qr_proc, cam_proc]:
        try:
            p.terminate()
            p.wait(timeout=3)
        except Exception:
            try:
                p.kill()
            except Exception:
                pass

    等待秒(5.0)

    print(f"[{_ts()}] 🔧 启动夹持 ...")
    夹爪(6)  # CLAMPING_CMD_START

    # ── 释放武器头 ──
    print(f"[{_ts()}] 释放夹爪 ...")
    夹爪(3)


    print(f"[{_ts()}] 旋转 180° ...")
    旋转(-180.0)
    等待旋转完成(-180.0)

    print(f"[{_ts()}] 前进 0.5m ...")
    前进(0.5)
    夹爪(0)  # 夹持角90°
    等待前进完成(0.5)

    print(f"[{_ts()}] 夹紧第二个武器头 ...")
    夹爪(1)  # GRAB
    print(f"[{_ts()}] ✅ 第二个武器头夹取完成")

    print(f"[{_ts()}] 后退 0.5m ...")
    前进并平移(-0.5, 0.0)
    等待组合移动完成(-0.5, 0.0)

    print(f"[{_ts()}] 旋转 180° ...")
    旋转(-180.0)
    等待旋转完成(-180.0)

    print(f"[{_ts()}] 🔧 调整位姿准备对接 ...")
    夹爪(5)  # CLAMPING_CMD_ADJUST — 调整底盘位姿

    print(f"[{_ts()}] ⏳ 等待 R1 对接武器杆 (10s) ...")
    等待秒(10.0)

    print(f"[{_ts()}] 🔧 对接完成，启动夹持流程 ...")
    夹爪(6)  # CLAMPING_CMD_START — 对接完成后启动夹持

    # ══════════════════════════════════════════════
    #  阶段 3: 梅林收集 R2
    # ══════════════════════════════════════════════
    print(f"\n[{_ts()}] ▶ 阶段 3: 梅林收集 R2")
    攀爬(0)

    actions = _shared.get("kfs_actions")
    first_col = _shared.get("kfs_first_col", 2)

    if actions is None:
        print(f"\n[{_ts()}] ❌ 未收到 KFS 路线（黑板 kfs_actions 为空）！")
        急停()
        return

    # ── 根据入口列选择接近距离 ──
    if first_col == 1:
        梅林入口_列1()
    elif first_col == 3:
        梅林入口_列3()
    else:
        梅林入口_列2()

    print(f"[{_ts()}] 左转 90° ...")
    旋转(90.0)
    等待旋转完成(90.0)

    # 如果入口有 KFS，先夹取再旋转
    if actions and actions[0]['type'] == 'entry_grab':
        print(f"\n  [{_ts()}] 入口KFS: {actions[0]['desc']}")
        _execute_action(actions[0])
        actions = actions[1:]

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
    等待秒(1.0)
    急停()
    print("\n" + "=" * 60)
    print(f"  ✅ 红方预选赛 ① 完成! {_ts()}")
    print("=" * 60)


if __name__ == "__main__":
    执行任务序列()
