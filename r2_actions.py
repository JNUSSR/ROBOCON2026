#!/usr/bin/env python3
"""
R2 共享动作库
=============
所有任务脚本 (mission_template_*.py) 共用此文件中的 ROS2 指令函数。

用法:
    from r2_actions import *

    # 直接调用
    急停(); 前进(1.2); 旋转(90); 夹爪(1); ...

    # 或使用规划器动作执行器
    for action in planner.plan_collect_2_r2():
        _execute_action(action)
"""

import os
import sys
import signal
import time
import math
import subprocess
from datetime import datetime
from typing import Optional

# ── 导出清单（供 Pylance 类型检查和 `from r2_actions import *` 使用）──
__all__ = [
    # 配置
    "ROS2_SETUP_BASH", "PUBLISH_TIMEOUT", "AVG_LINEAR_SPEED", "AVG_ANGULAR_SPEED", "STEP_GAP",
    # 工具
    "_ts", "_pub_raw", "_check_behavior_tree",
    # 朝向
    "_get_current_yaw", "旋转并验证", "_normalize_angle",
    # 动作
    "急停", "前进", "左移", "右移", "旋转", "组合移动", "前进并旋转", "左移并旋转", "右移并旋转", "前进并平移",
    "机械臂", "攀爬", "夹爪", "下台阶", "吸附墙", "上台阶",
    "武器头夹紧", "武器杆对接",
    # 等待
    "等待秒", "等待前进完成", "等待旋转完成", "等待吸附完成", "等待组合移动完成",
    # 武器检测
    "启动武器检测", "停止武器检测",
    # 执行器
    "_execute_action",
]


# ══════════════════════════════════════════════════════════════
# 配置常量
# ══════════════════════════════════════════════════════════════

# ── 路径：Docker 内统一 /workspace，宿主机兼容 ~/connect ──
_WORKSPACE = os.environ.get("R2_WORKSPACE", os.path.expanduser("~/connect"))
ROS2_SETUP_BASH = os.path.join(_WORKSPACE, "R2_ws/install/setup.bash")
PUBLISH_TIMEOUT = 8.0
AVG_LINEAR_SPEED = 0.55
AVG_ANGULAR_SPEED = 0.85
STEP_GAP = 0.3
ACCEL = 1.0    # 加速度 m/s²
DECEL = 1.5    # 减速度 m/s²

# ══════════════════════════════════════════════════════════════
# 内部工具
# ══════════════════════════════════════════════════════════════

_g_estop_sent = False


def _handle_sigint(sig, frame):
    global _g_estop_sent
    if not _g_estop_sent:
        _g_estop_sent = True
        print("\n\n⚠️  收到中断信号，正在急停...")
        _pub_raw("ros2 topic pub --once /r2/estop std_msgs/msg/Empty")
    sys.exit(0)


signal.signal(signal.SIGINT, _handle_sigint)


def _pub_raw(cmd: str) -> bool:
    if not _check_behavior_tree():
        print(f"\n[{_ts()}] ❌ 行为树已断开！请重启行为树后重试。")
        sys.exit(1)
    full_cmd = f"source {ROS2_SETUP_BASH} 2>/dev/null && {cmd}"
    try:
        result = subprocess.run(
            ["bash", "-c", full_cmd],
            capture_output=True, text=True, timeout=PUBLISH_TIMEOUT
        )
        if result.returncode != 0:
            err = result.stderr.strip() or result.stdout.strip()
            print(f"  ⚠ 话题发布失败: {cmd[:60]}...")
            if err:
                print(f"     {err[:200]}")
        return result.returncode == 0
    except subprocess.TimeoutExpired:
        print(f"  ⚠ 话题发布超时: {cmd[:60]}...")
        return False
    except Exception as e:
        print(f"  ⚠ 话题发布异常: {e}")
        return False


def _ts() -> str:
    return datetime.now().strftime("%H:%M:%S")


def _check_behavior_tree() -> bool:
    full_cmd = f"source {ROS2_SETUP_BASH} 2>/dev/null && ros2 node list 2>/dev/null | grep -q r2_behavior_tree"
    try:
        result = subprocess.run(["bash", "-c", full_cmd], capture_output=True, timeout=3.0)
        return result.returncode == 0
    except Exception:
        return False


# ── 武器检测相机生命周期 ──

_weapon_camera_proc: Optional[subprocess.Popen] = None

WEAPON_LAUNCH_FILE = os.path.join(
    _WORKSPACE, "cam_berxel/src/berxel_camera_ros2/launch/weapon.launch.py"
)


def 启动武器检测():
    """启动深度相机 + YOLO 武器检测管线（后台进程）。"""
    global _weapon_camera_proc
    if _weapon_camera_proc is not None:
        print(f"[{_ts()}] 📷 武器检测已在运行，跳过启动")
        return
    print(f"[{_ts()}] 📷 启动武器检测相机 + YOLO...")
    cmd = f"source {ROS2_SETUP_BASH} 2>/dev/null && ros2 launch {WEAPON_LAUNCH_FILE}"
    try:
        _weapon_camera_proc = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        # 等待相机和 YOLO 模型加载（约 5s）
        time.sleep(5.0)
        print(f"[{_ts()}] ✓ 武器检测就绪")
    except Exception as e:
        print(f"  ⚠ 武器检测启动失败: {e}")
        _weapon_camera_proc = None


def 停止武器检测():
    """关闭武器检测相机管线。"""
    global _weapon_camera_proc
    if _weapon_camera_proc is None:
        return
    print(f"[{_ts()}] 📷 关闭武器检测")
    try:
        _weapon_camera_proc.terminate()
        _weapon_camera_proc.wait(timeout=5.0)
    except Exception:
        try:
            _weapon_camera_proc.kill()
        except Exception:
            pass
    _weapon_camera_proc = None
    # 确保节点被彻底清理
    os.system("pkill -f wea_zong1 2>/dev/null; pkill -f berxel_camera 2>/dev/null")
    print(f"[{_ts()}] ✓ 武器检测已关闭")


# ══════════════════════════════════════════════════════════════
# 朝向读取 & 旋转验证
# ══════════════════════════════════════════════════════════════

def _get_current_yaw() -> Optional[float]:
    """从 /odin1/odometry 读取当前航向角 (rad)，失败返回 None。"""
    cmd = (
        f"source {ROS2_SETUP_BASH} 2>/dev/null && "
        f"ros2 topic echo --once --field pose.pose.orientation /odin1/odometry 2>/dev/null"
    )
    try:
        result = subprocess.run(
            ["bash", "-c", cmd], capture_output=True, text=True, timeout=3.0
        )
        import re
        nums = re.findall(r'[-]?\d+\.?\d*(?:e[+-]?\d+)?', result.stdout)
        if len(nums) >= 4:
            x, y, z, w = map(float, nums[:4])
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            return yaw
    except Exception:
        pass
    return None


def _normalize_angle(rad: float) -> float:
    """将角度归一化到 [-π, π]。"""
    return math.atan2(math.sin(rad), math.cos(rad))


def 旋转并验证(目标角度度: float, 容差度: float = 3.0, 最大重试: int = 3):
    """旋转并验证角度是否达标，未达标则重试剩余角度。"""
    total_target = math.radians(目标角度度)
    yaw_start = _get_current_yaw()
    if yaw_start is None:
        print(f"  [{_ts()}] ⚠ 无法读取当前朝向，直接旋转 {目标角度度:.0f}°")
        旋转(目标角度度)
        等待旋转完成(目标角度度)
        return

    for attempt in range(最大重试):
        yaw_now = _get_current_yaw()
        if yaw_now is None:
            旋转(math.degrees(total_target))
            等待旋转完成(abs(math.degrees(total_target)))
            return

        # 计算还需旋转多少
        rotated = _normalize_angle(yaw_now - yaw_start)
        remaining = _normalize_angle(total_target - rotated)

        旋转(math.degrees(remaining))
        等待旋转完成(abs(math.degrees(remaining)))

        yaw_check = _get_current_yaw()
        if yaw_check is None:
            print(f"  [{_ts()}] ⚠ 无法验证角度")
            return

        actual = _normalize_angle(yaw_check - yaw_start)
        error_deg = abs(math.degrees(_normalize_angle(total_target - actual)))

        if error_deg <= 容差度:
            print(f"  [{_ts()}] ✓ 旋转达标 (误差 {error_deg:.1f}°)")
            return
        else:
            print(f"  [{_ts()}] ⚠ 旋转偏差 {error_deg:.1f}°，重试 {attempt+2}/{最大重试}")

    print(f"  [{_ts()}] ⚠ 旋转验证失败，已达最大重试次数")


# ══════════════════════════════════════════════════════════════
# 动作指令
# ══════════════════════════════════════════════════════════════

def 急停():
    print(f"[{_ts()}] 🛑 急停")
    _pub_raw("ros2 topic pub --once /r2/estop std_msgs/msg/Empty")


def 前进(距离米: float):
    direction = "前进" if 距离米 >= 0 else "后退"
    print(f"[{_ts()}] ⬆ {direction} {abs(距离米):.2f}m")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: {距离米}, y: 0.0, z: 0.0}}"')


def 左移(距离米: float):
    direction = "左移" if 距离米 >= 0 else "右移"
    print(f"[{_ts()}] ⬅ {direction} {abs(距离米):.2f}m")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: 0.0, y: {距离米}, z: 0.0}}"')


def 右移(距离米: float):
    左移(-距离米)


def 旋转(角度度: float):
    rad = math.radians(角度度)
    direction = "左转" if 角度度 >= 0 else "右转"
    print(f"[{_ts()}] 🔄 {direction} {abs(角度度):.0f}°")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: 0.0, y: 0.0, z: {rad}}}"')


def 组合移动(前向米: float = 0.0, 左移米: float = 0.0, 旋转度: float = 0.0):
    rad = math.radians(旋转度)
    print(f"[{_ts()}] 🔀 前进{前向米:.1f}m + 左移{左移米:.1f}m + 旋转{旋转度:.0f}°")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: {前向米}, y: {左移米}, z: {rad}}}"')


def 前进并旋转(前向米: float, 旋转度: float):
    """同时前进平移和转向。"""
    rad = math.radians(旋转度)
    dir_forward = "前进" if 前向米 >= 0 else "后退"
    dir_turn = "左转" if 旋转度 >= 0 else "右转"
    print(f"[{_ts()}] 🔀 {dir_forward}{abs(前向米):.2f}m + {dir_turn}{abs(旋转度):.0f}°")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: {前向米}, y: 0.0, z: {rad}}}"')


def 左移并旋转(左移米: float, 旋转度: float):
    """同时左移和转向。"""
    rad = math.radians(旋转度)
    dir_lateral = "左移" if 左移米 >= 0 else "右移"
    dir_turn = "左转" if 旋转度 >= 0 else "右转"
    print(f"[{_ts()}] 🔀 {dir_lateral}{abs(左移米):.2f}m + {dir_turn}{abs(旋转度):.0f}°")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: 0.0, y: {左移米}, z: {rad}}}"')


def 右移并旋转(右移米: float, 旋转度: float):
    """同时右移和转向。"""
    左移并旋转(-右移米, 旋转度)


def 前进并平移(前向米: float, 左移米: float):
    """同时前进和平移（不旋转）。"""
    dir_forward = "前进" if 前向米 >= 0 else "后退"
    dir_lateral = "左移" if 左移米 >= 0 else "右移"
    print(f"[{_ts()}] 🔀 {dir_forward}{abs(前向米):.2f}m + {dir_lateral}{abs(左移米):.2f}m")
    _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
             f'"{{x: {前向米}, y: {左移米}, z: 0.0}}"')


def 机械臂(动作: int, 目标臂: int = 0):
    """
    控制机械臂（V4 支持双臂）。
    参数:
        动作   — 0=空闲, 1=绘制KFS 20cm, 2=绘制KFS 40cm, 3=从下方绘制, 4=放入二号位
        目标臂 — 0=左臂(默认), 1=右臂, 2=双臂同步
    示例:
        机械臂(1)         # 左臂绘制 KFS
        机械臂(1, 1)      # 右臂绘制 KFS
        机械臂(0, 2)      # 双臂同时停止
    """
    arm_names = {0: "左臂", 1: "右臂", 2: "双臂"}
    action_names = {0: "空闲", 1: "绘制KFS 20cm", 2: "绘制KFS 40cm", 3: "从下方绘制", 4: "放入二号位"}
    print(f"[{_ts()}] 🦾 机械臂 [{arm_names.get(目标臂, f'未知({目标臂})')}] → {action_names.get(动作, f'未知({动作})')}")
    _pub_raw(f'ros2 topic pub --once /r2/arm_target std_msgs/msg/Int32 "{{data: {目标臂}}}"')
    _pub_raw(f'ros2 topic pub --once /r2/arm_cmd std_msgs/msg/Int32 "{{data: {动作}}}"')


def 攀爬(指令: int):
    names = {0: "初始20cm", 1: "准备40cm", 2: "上爬20cm", 3: "上爬40cm", 4: "下降20cm",
             5: "武器头夹紧", 6: "武器杆对接"}
    print(f"[{_ts()}] 🪜 攀爬 → {names.get(指令, f'未知({指令})')}")
    _pub_raw(f'ros2 topic pub --once /r2/climbing_cmd std_msgs/msg/Int32 "{{data: {指令}}}"')


def 武器头夹紧():
    """攀爬机构 → 夹紧武器端头 (CLIMBING_CMD_WEAPON_HEAD_CLAMP_START = 5)"""
    攀爬(5)


def 武器杆对接():
    """攀爬机构 → 对接武器长杆 (CLIMBING_CMD_WEAPON_ROD_DOCK_START = 6)"""
    攀爬(6)


def 夹爪(指令: int):
    names = {0: "夹持角90°", 1: "闭合", 2: "复位0°", 3: "释放"}
    print(f"[{_ts()}] ✋ 夹爪 → {names.get(指令, f'未知({指令})')}")
    _pub_raw(f'ros2 topic pub --once /r2/clamping_cmd std_msgs/msg/Int32 "{{data: {指令}}}"')


def 下台阶(前距: float = 0.2, 后距: float = 0.3):
    """下台阶封装：先前进接近 → 攀爬下降 → 再前进离开。"""
    print(f"[{_ts()}] 🪜 下台阶: 前移{前距:.1f}m → 下降20cm → 后移{后距:.1f}m")
    if abs(前距) > 0.01:
        前进(前距)
        等待前进完成(前距)
    攀爬(4)
    等待秒(10.0)
    if abs(后距) > 0.01:
        前进(后距)
        等待前进完成(后距)


def 吸附墙():
    print(f"[{_ts()}] 🧱 吸附到最近墙方向")
    _pub_raw("ros2 topic pub --once /r2/snap_wall std_msgs/msg/Empty")


def 上台阶(前距: float = 0.3, 上爬指令: int = 2, 后距: float = 0.3):
    """上台阶封装：先前进接近 → 攀爬 → 再前进登顶。"""
    names = {2: "上爬20cm", 3: "上爬40cm"}
    print(f"[{_ts()}] 🪜 上台阶: 前移{前距:.1f}m → {names.get(上爬指令, str(上爬指令))} → 后移{后距:.1f}m")
    前进(前距)
    等待前进完成(前距)
    攀爬(上爬指令)
    等待秒(8.0)
    if abs(后距) > 0.01:
        前进(后距)
        等待前进完成(后距)


# ══════════════════════════════════════════════════════════════
# 等待函数
# ══════════════════════════════════════════════════════════════

def 等待秒(秒数: float):
    print(f"[{_ts()}] ⏳ 等待 {秒数:.1f}s ...")
    time.sleep(秒数)


def _compute_linear_time(距离米: float) -> float:
    """梯形速度曲线下的移动时间（含加速+匀速+减速段）。"""
    d = abs(距离米)
    if d < 0.001:
        return 0.0
    d_acc = AVG_LINEAR_SPEED ** 2 / (2 * ACCEL)
    d_dec = AVG_LINEAR_SPEED ** 2 / (2 * DECEL)
    if d >= d_acc + d_dec:
        # 梯形: 加速段 + 匀速段 + 减速段
        return (AVG_LINEAR_SPEED / ACCEL +
                AVG_LINEAR_SPEED / DECEL +
                (d - d_acc - d_dec) / AVG_LINEAR_SPEED)
    else:
        # 三角形: 未达最高速即减速
        v_peak = math.sqrt(2 * ACCEL * DECEL * d / (ACCEL + DECEL))
        return v_peak / ACCEL + v_peak / DECEL


def 等待前进完成(距离米: float, 额外秒: float = 0.8):
    t = _compute_linear_time(距离米) + 额外秒 + STEP_GAP
    print(f"[{_ts()}] ⏳ 等待直线移动 ({abs(距离米):.2f}m 估算 {t:.1f}s) ...")
    time.sleep(t)


def 等待旋转完成(角度度: float, 额外秒: float = 0.3):
    t = min(5.0, abs(math.radians(角度度)) / AVG_ANGULAR_SPEED + 额外秒 + STEP_GAP)
    print(f"[{_ts()}] ⏳ 等待旋转 ({abs(角度度):.0f}° 估算 {t:.1f}s) ...")
    time.sleep(t)


def 等待组合移动完成(前向米: float = 0.0, 左移米: float = 0.0, 旋转度: float = 0.0, 额外秒: float = 0.8):
    """等待组合移动完成，取前进/左移/旋转中估算时间最长者。
    前进/左移使用梯形速度曲线，旋转使用简化的匀速模型。"""
    t_forward = _compute_linear_time(前向米) + 额外秒 + STEP_GAP if abs(前向米) > 0.01 else 0
    t_lateral = _compute_linear_time(左移米) + 额外秒 + STEP_GAP if abs(左移米) > 0.01 else 0
    t_angular = abs(math.radians(旋转度)) / AVG_ANGULAR_SPEED + 额外秒 + STEP_GAP if abs(旋转度) > 0.01 else 0
    t = max(t_forward, t_lateral, t_angular)
    parts = []
    if abs(前向米) > 0.01:
        parts.append(f"前进{abs(前向米):.2f}m")
    if abs(左移米) > 0.01:
        parts.append(f"{'左移' if 左移米 >= 0 else '右移'}{abs(左移米):.2f}m")
    if abs(旋转度) > 0.01:
        parts.append(f"旋转{abs(旋转度):.0f}°")
    print(f"[{_ts()}] ⏳ 等待组合移动 ({' + '.join(parts)} 估算 {t:.1f}s) ...")
    time.sleep(t)


def 等待吸附完成():
    print(f"[{_ts()}] ⏳ 等待吸附墙完成（2.5s）...")
    time.sleep(2.5)


# ══════════════════════════════════════════════════════════════
# 规划器动作 → ROS2 指令执行器
# ══════════════════════════════════════════════════════════════

def _execute_action(action: dict) -> None:
    """将 kfs_planner 输出的动作字典转为 ROS2 指令并执行。"""
    from kfs_planner import KFSPlanner

    atype = action["type"]
    params = action.get("params", {})

    if atype == "entry_grab":
        kfs = params["kfs"]
        target_arm = params.get("target_arm", 0)  # 0=左臂, 1=右臂
        dh = KFSPlanner.height_at(kfs[0], kfs[1]) - 0
        if dh in (200, 400):
            机械臂(1, target_arm)
        等待秒(1.5)
        夹爪(0)
        等待秒(0.7)
        夹爪(1)
        等待秒(1.0)
        机械臂(0, target_arm)
        等待秒(0.5)

    elif atype == "rotate":
        deg = params["degrees"]
        pre_arm = params.get("pre_arm")
        if pre_arm is not None:
            机械臂(1, pre_arm)  # 边旋转边伸臂
        旋转并验证(deg)

    elif atype == "combo":
        fwd = params.get("forward", 0.0)
        lat = params.get("lateral", 0.0)
        deg = params.get("rotate_deg", 0.0)
        pre_arm = params.get("pre_arm")
        if pre_arm is not None:
            机械臂(1, pre_arm)  # 边移动边伸臂

        if abs(deg) > 0.5:
            # 有旋转分量 → 记录起始 yaw，执行后验证
            yaw_before = _get_current_yaw()
            组合移动(fwd, lat, deg)
            等待组合移动完成(前向米=fwd, 左移米=lat, 旋转度=deg)
            if yaw_before is not None:
                yaw_after = _get_current_yaw()
                if yaw_after is not None:
                    actual = _normalize_angle(yaw_after - yaw_before)
                    expected = math.radians(deg)
                    error = math.degrees(_normalize_angle(expected - actual))
                    if abs(error) > 3.0:
                        print(f"  [{_ts()}] ⚠ combo旋转偏差 {error:.1f}°，补旋转 {error:.1f}°")
                        旋转(error)
                        等待旋转完成(abs(error))
                    else:
                        print(f"  [{_ts()}] ✓ combo旋转达标 (误差 {error:.1f}°)")
        else:
            组合移动(fwd, lat, deg)
            等待组合移动完成(前向米=fwd, 左移米=lat, 旋转度=deg)

    elif atype == "climb":
        cmd = params["cmd"]
        pre_arm = params.get("pre_arm")
        if pre_arm is not None:
            机械臂(1, pre_arm)  # 边攀爬边伸臂
        # 上坡: 前移0.3m接近 → 攀爬 → 后移0.3m到中心
        # 下坡: 直接攀爬 → 后移0.3m到中心
        if cmd == 2:
            上台阶(前距=0.3, 上爬指令=2, 后距=0.3)
        elif cmd == 4:
            下台阶(前距=0.0, 后距=0.3)
            攀爬(0)
            等待秒(1.0)

    elif atype == "forward":
        # 爬升/下降已完成后移0.3m到达格子中心，无需额外前进
        等待秒(0.1)

    elif atype == "grab":
        arm_dh = params["delta_mm"]
        target_arm = params.get("target_arm", 0)  # 0=左臂, 1=右臂
        pre_armed = params.get("pre_armed", False)
        # 伸臂：高度差 200/400 伸臂(1)，-200 也先伸臂(1) 再夹取
        if arm_dh in (200, 400, -200):
            if not pre_armed:
                机械臂(1, target_arm)
                等待秒(1.5)  # 未预伸则等伸臂
            else:
                等待秒(0.3)  # 预伸已完成，仅等余量
        夹爪(0)
        等待秒(0.7)
        夹爪(1)
        等待秒(1.0)
        机械臂(0, target_arm)
        等待秒(0.5)

    else:
        print(f"  ⚠ 未知动作类型: {atype}，跳过")
