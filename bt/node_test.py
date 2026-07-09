#!/usr/bin/env python3
"""
R2 节点测试工具
===============
独立测试各个 ROS2 节点和话题，不依赖完整任务流程。

用法:
    python3 bt/node_test.py              # 交互菜单
    python3 bt/node_test.py weapon       # 测试武器检测
    python3 bt/node_test.py airtag       # 测试 airtag 定位
    python3 bt/node_test.py kfs          # 测试 KFS 扫描
    python3 bt/node_test.py topic <名称>  # 监听话题
    python3 bt/node_test.py move         # 基础动作测试
    python3 bt/node_test.py all          # 全部测试

前提: 行为树已启动 (python3 bt/r2_behavior_tree.py)
"""

import os
import sys
import time
import signal
import subprocess
from datetime import datetime

# 添加 workspace 根目录到路径
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from bt.r2_actions import *


# ══════════════════════════════════════════════════════════════
# 工具函数
# ══════════════════════════════════════════════════════════════

def _ts() -> str:
    return datetime.now().strftime("%H:%M:%S")


def _sep(title: str = ""):
    print(f"\n{'='*55}")
    if title:
        print(f"  {title}")
        print(f"{'='*55}")


def _ok(msg: str = ""):
    print(f"  ✅ {msg}" if msg else "  ✅ PASS")


def _fail(msg: str = ""):
    print(f"  ❌ {msg}" if msg else "  ❌ FAIL")


def _warn(msg: str):
    print(f"  ⚠️  {msg}")


def _check_topic(topic: str, timeout: float = 2.0) -> bool:
    """检查话题是否存在且有消息。"""
    try:
        result = subprocess.run(
            ["bash", "-c",
             f"source {ROS2_SETUP_BASH} 2>/dev/null && "
             f"ros2 topic echo --once {topic} 2>/dev/null"],
            capture_output=True, text=True, timeout=timeout
        )
        return bool(result.stdout.strip())
    except subprocess.TimeoutExpired:
        return False
    except Exception:
        return False


def _list_nodes() -> list:
    """列出当前运行中的 ROS2 节点。"""
    try:
        result = subprocess.run(
            ["bash", "-c",
             f"source {ROS2_SETUP_BASH} 2>/dev/null && "
             f"ros2 node list 2>/dev/null"],
            capture_output=True, text=True, timeout=3.0
        )
        return [n.strip() for n in result.stdout.strip().split('\n') if n.strip()]
    except Exception:
        return []


# ══════════════════════════════════════════════════════════════
# 测试用例
# ══════════════════════════════════════════════════════════════

def test_basic_connection():
    """测试基础 ROS2 连接。"""
    _sep("基础连接测试")

    # 检查行为树节点
    nodes = _list_nodes()
    print(f"  运行中节点: {len(nodes)} 个")
    for n in nodes[:10]:
        print(f"    - {n}")

    bt_running = any('behavior_tree' in n.lower() or 'r2' in n.lower() for n in nodes)
    if bt_running:
        _ok("行为树节点在线")
    else:
        _warn("未检测到行为树节点，请先启动: python3 bt/r2_behavior_tree.py")

    # 检查关键话题
    topics_to_check = [
        ('/move_relative', '底盘移动指令'),
        ('/r2/climbing_cmd', '攀爬指令'),
        ('/r2/clamping_cmd', '夹爪指令'),
    ]
    for topic, desc in topics_to_check:
        has = _check_topic(topic, timeout=1.0)
        if has:
            _ok(f"{desc} ({topic})")
        else:
            _warn(f"{desc} ({topic}) 无消息")


def test_weapon_detection():
    """测试武器检测节点：启动 → 等待检测 → 停止。"""
    _sep("武器检测测试")

    print(f"  [{_ts()}] 启动武器检测...")
    启动武器检测()
    等待秒(2.0)

    # 检查相机话题
    print(f"  [{_ts()}] 检查相机数据...")
    has_color = _check_topic('/color/color_raw', timeout=3.0)
    has_depth = _check_topic('/depth/depth_raw', timeout=3.0)

    if has_color:
        _ok("RGB 图像 (/color/color_raw)")
    else:
        _fail("RGB 图像 (/color/color_raw)")

    if has_depth:
        _ok("深度图像 (/depth/depth_raw)")
    else:
        _fail("深度图像 (/depth/depth_raw)")

    # 检查检测结果话题
    print(f"  [{_ts()}] 等待武器检测结果 (最多 15s)...")
    detected = 等待武器检测(超时秒=15.0)
    if detected:
        _ok("武器检测成功")
    else:
        _warn("15s 内未检测到武器（可能视野内无目标）")

    # 检查节点
    nodes = _list_nodes()
    yolo_nodes = [n for n in nodes if 'wea' in n.lower() or 'box' in n.lower()]
    if yolo_nodes:
        _ok(f"YOLO 节点运行中: {yolo_nodes}")

    _sep()
    停止武器检测()
    _ok("武器检测测试完成")


def test_airtag_detection():
    """测试 airtag 检测节点：启动 → 等待对准 → 停止。"""
    _sep("Airtag R1 定位测试")

    print(f"  [{_ts()}] 启动 airtag 检测...")
    启动airtag检测()
    等待秒(3.0)

    # 检查 airtag 话题
    has_status = _check_topic('/airtag/status', timeout=2.0)
    has_result = _check_topic('/airtag/result_img', timeout=2.0)

    if has_status:
        _ok("状态话题 (/airtag/status)")
    else:
        _warn("状态话题无消息（节点可能未正确启动）")

    if has_result:
        _ok("可视化话题 (/airtag/result_img)")
    else:
        _warn("可视化话题无消息")

    # 等待对准
    print(f"  [{_ts()}] 等待 airtag 对准 (最多 15s)...")
    aligned = 等待airtag对准(超时秒=15.0)
    if aligned:
        _ok("airtag 对准成功")
    else:
        _warn("15s 内未对准（可能视野内无标签）")

    _sep()
    停止airtag检测()
    _ok("airtag 测试完成")


def test_kfs_scan():
    """测试 KFS 扫描框架。"""
    _sep("KFS 扫描测试")

    print(f"  [{_ts()}] 调用扫描KFS信息（框架模式）...")
    result = 扫描KFS信息(超时秒=5.0)
    if result:
        layout = 获取KFS布局()
        print(f"  扫描结果: {layout}")
        _ok("KFS 扫描成功")
    else:
        _warn("KFS 扫描超时（功能待实现）")

    # 验证布局格式
    layout = 获取KFS布局()
    print(f"  当前布局: {layout}")
    if isinstance(layout, dict):
        _ok("布局格式正确 (dict)")
    else:
        _fail("布局格式错误")


def test_basic_move():
    """测试基础移动指令。"""
    _sep("基础动作测试")

    print(f"  [{_ts()}] ⚠️  即将执行小幅度移动，确保周围无障碍物！")
    print(f"  按 Enter 继续，Ctrl+C 取消...")
    try:
        input()
    except (KeyboardInterrupt, EOFError):
        print("\n  已取消")
        return

    # 急停测试
    print(f"  [{_ts()}] 测试急停...")
    急停()
    等待秒(0.3)
    _ok("急停指令已发送")

    # 微动测试
    print(f"  [{_ts()}] 测试微前进 0.2m...")
    前进(0.2)
    等待前进完成(0.2)
    等待秒(0.5)

    print(f"  [{_ts()}] 测试后退 0.2m...")
    前进(-0.2)
    等待前进完成(0.2)
    等待秒(0.5)

    急停()
    _ok("基础动作测试完成")


def test_descend():
    """测试 前进平移并伸臂（无攀爬）。"""
    _sep("前进平移并伸臂测试")

    print(f"  [{_ts()}] ⚠️  即将前进+侧移，确保周围安全！")
    print(f"  按 Enter 继续，Ctrl+C 取消...")
    try:
        input()
    except (KeyboardInterrupt, EOFError):
        print("\n  已取消")
        return

    print(f"  [{_ts()}] 测试 前进平移并伸臂: 后退0.2m + 右移0.25m + 左臂...")
    前进平移并伸臂(前向米=0.2, 左移米=-0.25, 臂动作=0, 目标臂=1)
    等待秒(2.5)
    _ok("完成")


def test_topic_monitor(topic: str):
    """监听指定话题。"""
    _sep(f"话题监听: {topic}")

    print(f"  按 Ctrl+C 停止监听\n")
    try:
        subprocess.run(
            ["bash", "-c",
             f"source {ROS2_SETUP_BASH} 2>/dev/null && "
             f"ros2 topic echo {topic}"],
            timeout=60
        )
    except subprocess.TimeoutExpired:
        pass
    except KeyboardInterrupt:
        print("\n  监听已停止")


def test_all():
    """运行全部测试（不含移动）。"""
    _sep("R2 全节点测试")
    print(f"  开始时间: {_ts()}")
    print(f"  注意: 确保行为树已启动!")

    tests = [
        ("基础连接", test_basic_connection),
        ("武器检测", test_weapon_detection),
        ("airtag 定位", test_airtag_detection),
        ("KFS 扫描", test_kfs_scan),
    ]

    passed = 0
    failed = 0
    for name, func in tests:
        try:
            func()
            passed += 1
        except Exception as e:
            print(f"  ❌ {name} 测试异常: {e}")
            failed += 1
        急停()
        等待秒(0.5)

    # 确保清理所有子进程
    try:
        停止武器检测()
    except Exception:
        pass
    try:
        停止airtag检测()
    except Exception:
        pass

    _sep("测试汇总")
    print(f"  通过: {passed}  失败: {failed}  总计: {len(tests)}")
    print(f"  结束时间: {_ts()}")


# ══════════════════════════════════════════════════════════════
# 交互菜单
# ══════════════════════════════════════════════════════════════

MENU = """
╔══════════════════════════════════════════════╗
║         R2 节点测试工具                       ║
╠══════════════════════════════════════════════╣
║  1. 基础连接测试                             ║
║  2. 武器检测测试 (YOLO + 深度相机)            ║
║  3. airtag 定位测试 (AprilTag + R1)          ║
║  4. KFS 扫描测试 (框架)                      ║
║  5. 基础动作测试 (微动 0.2m)                  ║
║  6. 前进平移并伸臂测试                     ║
║  7. 话题监听 (手动输入话题名)                  ║
║  7. 话题监听 (手动输入话题名)                  ║
║  8. 全部测试 (不含移动)                       ║
║  9. 查看运行中节点                            ║
║  0. 退出                                     ║
╚══════════════════════════════════════════════╝
"""


def interactive_menu():
    """交互式菜单。"""
    while True:
        print(MENU)
        try:
            choice = input("  请选择 [0-9]: ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n  退出")
            break

        if choice == '0':
            print("  退出测试工具")
            break
        elif choice == '1':
            test_basic_connection()
        elif choice == '2':
            test_weapon_detection()
        elif choice == '3':
            test_airtag_detection()
        elif choice == '4':
            test_kfs_scan()
        elif choice == '5':
            test_basic_move()
        elif choice == '6':
            test_descend()
        elif choice == '7':
            topic = input("  输入话题名 (如 /airtag/status): ").strip()
            if topic:
                test_topic_monitor(topic)
        elif choice == '8':
            test_all()
        elif choice == '9':
            _sep("运行中节点")
            nodes = _list_nodes()
            for i, n in enumerate(nodes, 1):
                print(f"  {i}. {n}")
            if not nodes:
                print("  (无节点)")
        else:
            print("  无效选择，请重试")


# ══════════════════════════════════════════════════════════════
# 入口
# ══════════════════════════════════════════════════════════════

if __name__ == "__main__":
    # 注册 Ctrl+C 处理
    def _on_sigint(sig, frame):
        print("\n\n  测试中断，发送急停...")
        急停()
        sys.exit(0)

    signal.signal(signal.SIGINT, _on_sigint)

    if len(sys.argv) > 1:
        cmd = sys.argv[1].lower()
        if cmd == 'weapon':
            test_weapon_detection()
        elif cmd == 'airtag':
            test_airtag_detection()
        elif cmd == 'kfs':
            test_kfs_scan()
        elif cmd == 'move':
            test_basic_move()
        elif cmd == 'descend':
            test_descend()
        elif cmd == 'topic':
            if len(sys.argv) > 2:
                test_topic_monitor(sys.argv[2])
            else:
                print("用法: python3 bt/node_test.py topic <话题名>")
        elif cmd == 'all':
            test_all()
        elif cmd == 'check':
            test_basic_connection()
        elif cmd in ('menu', 'help', '-h', '--help'):
            print(__doc__)
            print("快捷命令: weapon | airtag | kfs | move | topic <名> | all | check")
        else:
            print(f"未知命令: {cmd}")
            print("可用: weapon | airtag | kfs | move | topic <名> | all | check | menu")
    else:
        interactive_menu()
