#!/usr/bin/env python3
"""
测试脚本: 前进 83cm → 右移 7cm → 武器夹取
用法: python3 bt/test_grab.py
需先启动行为树
"""

import sys
import time
sys.path.insert(0, '/workspace')
from bt.r2_actions import *

print("=" * 40)
print("  前进 0.70m → 前进 0.23m + 右移 0.065m → 武器夹取")
print("=" * 40)

# 前进 70cm
print("▶ 前进 0.70m ...")
前进(0.70)
等待前进完成(0.70)

# 前进 23cm + 右移 5cm (同时)
print("▶ 前进 0.23m + 右移 0.065m ...")
前进并平移(0.23, -0.065)
time.sleep(1.0)
急停()
time.sleep(0.5)

# 夹取
print("▶ 夹紧 ...")
夹爪(1)  # GRAB
time.sleep(1)

# 举臂
print("▶ 举臂(DOCK) ...")
夹爪(4)  # MOVE_TO_DOCK
time.sleep(1)

# 急停
急停()
print("✅ 完成")
