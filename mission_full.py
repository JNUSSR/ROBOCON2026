#!/usr/bin/env python3
"""
R2 全流程比赛脚本
==================
按次序串联三个赛区: 武馆 → 梅林 → 对抗区

┌─────────────────────────────────────────────────────────────┐
│  使用方式:                                                   │
│  1. 先启动行为树:  python3 ~/connect/r2_behavior_tree.py      │
│  2. 运行本脚本:    python3 ~/connect/mission_full.py          │
│                                                             │
│  紧急停止: 按 Ctrl+C 会发送急停指令                            │
└─────────────────────────────────────────────────────────────┘
"""

import subprocess
import sys
import os
from datetime import datetime

SCRIPTS = [
    ("武馆 组装兵器",    "mission_wuguan.py"),
    ("梅林 收集R2",     "mission_kfs.py"),
    ("对抗区 九宫格",    "mission_duikang.py"),
]

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


def _ts() -> str:
    return datetime.now().strftime("%H:%M:%S")


def 执行全流程():
    print("=" * 60)
    print("  R2 全流程比赛 — 武馆 → 梅林 → 对抗区")
    print(f"  开始时间: {_ts()}")
    print("=" * 60)

    for i, (name, script) in enumerate(SCRIPTS):
        path = os.path.join(SCRIPT_DIR, script)
        print(f"\n{'=' * 60}")
        print(f"  [{_ts()}] ▶ 第 {i+1}/3 阶段: {name}")
        print(f"  [{_ts()}]    脚本: {path}")
        print(f"{'=' * 60}")
        try:
            result = subprocess.run(
                [sys.executable, path],
                cwd=SCRIPT_DIR,
                check=False,
            )
            if result.returncode != 0:
                print(f"\n[{_ts()}] ❌ {name} 异常退出 (code={result.returncode})，流程中止！")
                return
        except KeyboardInterrupt:
            print(f"\n\n[{_ts()}] ⚠ 用户中断，流程中止")
            return
        except Exception as e:
            print(f"\n[{_ts()}] ❌ {name} 启动失败: {e}")
            return

    print("\n" + "=" * 60)
    print(f"  ✅ 全流程完成! 结束时间: {_ts()}")
    print("=" * 60)


if __name__ == "__main__":
    print("""
╔══════════════════════════════════════════════════════════╗
║     R2 全流程比赛脚本 — 武馆 → 梅林 → 对抗区              ║
║                                                          ║
║  前提: 行为树已启动 (python3 r2_behavior_tree.py)         ║
║  紧急: 按 Ctrl+C 急停                                    ║
╚══════════════════════════════════════════════════════════╝
""")
    input("按 Enter 开始全流程...")
    执行全流程()
