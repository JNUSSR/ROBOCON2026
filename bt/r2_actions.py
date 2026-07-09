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
from typing import Optional, Tuple, Dict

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
    "前进平移并伸臂",
    "机械臂", "攀爬", "夹爪", "下台阶", "吸附墙", "上台阶", "上台阶带侧移", "下台阶带侧移", "吸KFS_20cm",
    "武器头夹紧", "武器杆对接",
    # 组合动作
    "左移并展开机械臂", "右移并展开机械臂",
    # 速度控制
    "设置速度倍率",
    # 等待
    "等待秒", "等待前进完成", "等待旋转完成", "等待吸附完成", "等待组合移动完成",
    # 武器检测
    "启动武器检测", "停止武器检测",
    # airtag 检测 + 上R1
    "启动airtag检测", "等待airtag对准", "停止airtag检测", "三区上R1",
    # 武器检测超时
    "等待武器检测",
    # KFS 扫描
    "扫描KFS信息", "获取KFS布局",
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
AVG_LINEAR_SPEED = 1.00  # 最大线速度 m/s
AVG_ANGULAR_SPEED = 1.70
STEP_GAP = 0.0   # 缓冲余量（已最小化）
ACCEL = 2.0    # 加速度 m/s²
DECEL = 2.0    # 减速度 m/s²
CMD_ADVANCE = 0.0  # 提前发指令秒数（0=关闭）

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


def _pub_raw(cmd: str, retries: int = 3) -> bool:
    if not _check_behavior_tree():
        print(f"\n[{_ts()}] ❌ 行为树已断开！请重启行为树后重试。")
        sys.exit(1)
    # 关键指令加 reliable QoS 防丢
    if "ros2 topic pub --once" in cmd and "--qos-reliability" not in cmd:
        cmd = cmd.replace("--once", "--once --qos-reliability reliable", 1)
    full_cmd = f"source {ROS2_SETUP_BASH} 2>/dev/null && {cmd}"
    for i in range(retries):
        try:
            result = subprocess.run(
                ["bash", "-c", full_cmd],
                capture_output=True, text=True, timeout=PUBLISH_TIMEOUT
            )
            if result.returncode == 0:
                return True
            if i < retries - 1:
                time.sleep(0.2)
        except subprocess.TimeoutExpired:
            if i == retries - 1:
                print(f"  ⚠ 话题发布超时: {cmd[:60]}...")
            else:
                time.sleep(0.2)
        except Exception as e:
            if i == retries - 1:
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
    _WORKSPACE, "cam_berxel/cam_berxel/src/berxel_camera_ros2/launch/weapon.launch.py"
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
# 三区 airtag 检测 + 上R1
# ══════════════════════════════════════════════════════════════

_airtag_camera_proc: Optional[subprocess.Popen] = None

AIRTAG_LAUNCH_FILE = os.path.join(
    _WORKSPACE, "cam_berxel/cam_berxel/src/berxel_camera_ros2/launch/airtag_r1.launch.py"
)


def 启动airtag检测():
    """启动 Berxel 深度相机 + AprilTag R1 定位节点（后台进程）。"""
    global _airtag_camera_proc
    if _airtag_camera_proc is not None:
        print(f"[{_ts()}] 🏷️ airtag 检测已在运行，跳过启动")
        return
    print(f"[{_ts()}] 🏷️ 启动 airtag R1 定位相机 + AprilTag...")
    cmd = f"source {ROS2_SETUP_BASH} 2>/dev/null && ros2 launch {AIRTAG_LAUNCH_FILE}"
    try:
        _airtag_camera_proc = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        # 等待相机和 AprilTag 检测器加载（约 5s）
        time.sleep(5.0)
        print(f"[{_ts()}] ✓ airtag 检测就绪")
    except Exception as e:
        print(f"  ⚠ airtag 检测启动失败: {e}")
        _airtag_camera_proc = None


def 停止airtag检测():
    """关闭 airtag R1 定位相机管线。"""
    global _airtag_camera_proc
    if _airtag_camera_proc is None:
        return
    print(f"[{_ts()}] 🏷️ 关闭 airtag 检测")
    try:
        _airtag_camera_proc.terminate()
        _airtag_camera_proc.wait(timeout=5.0)
    except Exception:
        try:
            _airtag_camera_proc.kill()
        except Exception:
            pass
    _airtag_camera_proc = None
    # 确保节点被彻底清理
    os.system("pkill -f airtag_r1 2>/dev/null; pkill -f berxel_camera 2>/dev/null")
    print(f"[{_ts()}] ✓ airtag 检测已关闭")


def 等待airtag对准(超时秒: float = 20.0) -> bool:
    """
    阻塞等待 airtag 节点报告"已对准"状态。
    通过 ros2 topic echo 监听 /airtag/status，当值为 2 时返回 True。
    """
    print(f"[{_ts()}] 🎯 等待 airtag 对准 R1（超时 {超时秒:.0f}s）...")
    start = time.time()
    while time.time() - start < 超时秒:
        try:
            result = subprocess.run(
                ["bash", "-c",
                 f"source {ROS2_SETUP_BASH} 2>/dev/null && "
                 f"ros2 topic echo --once --field data /airtag/status 2>/dev/null"],
                capture_output=True, text=True, timeout=3.0
            )
            output = result.stdout.strip()
            if output == "2":
                elapsed = time.time() - start
                print(f"[{_ts()}] ✓ airtag 已对准！(耗时 {elapsed:.1f}s)")
                return True
        except subprocess.TimeoutExpired:
            pass
        except Exception:
            pass
        time.sleep(0.5)

    print(f"[{_ts()}] ⚠ airtag 对准超时 ({超时秒:.0f}s)")
    return False


def 三区上R1():
    """
    三区完整流程：初始化夹爪 → 启动 airtag 检测 → 像素对齐 → 爬升登 R1。
    对齐逻辑与 shangv4.1.py 一致：像素在矩形区内 + 角度偏差小 + 连续 10 帧确认。
    """
    print(f"[{_ts()}] 🚀 === 三区：airtag 定位 + 上R1 开始 ===")

    # ── ① 初始化（与 shangv4.1.py reset_clamping 一致）──
    print(f"[{_ts()}] ✋ 夹爪转到 airtag 识别位置")
    夹爪(7)
    等待秒(1.0)
    print(f"[{_ts()}] 🦿 攀爬机构进入 40cm 准备姿态")
    攀爬(1)   # CLIMBING_CMD_PREPARE_40CM
    等待秒(1.5)

    # ── ② 启动 airtag 检测 ──
    启动airtag检测()

    # ── ③ 等待像素对齐（shangv4.1.py: 像素距离 + 角度 + 连续确认）──
    对准成功 = 等待airtag对准(超时秒=20.0)
    if not 对准成功:
        print(f"[{_ts()}] ⚠ airtag 对准失败，终止上R1流程")
        停止airtag检测()
        return

    # ── ④ 爬升 40cm（与 shangv4.1.py do_climb 一致）──
    print(f"[{_ts()}] 🦿 进入 20cm 初始姿态")
    攀爬(0)   # CLIMBING_CMD_INIT_POSE
    等待秒(3.0)
    print(f"[{_ts()}] 🚀 执行 40cm 上台阶！")
    攀爬(3)   # CLIMBING_CMD_EXECUTE_UP_40CM
    等待秒(7.0)
    print(f"[{_ts()}] ✅ 爬升动作完成")

    # ── ⑤ 清理 ──
    停止airtag检测()
    print(f"[{_ts()}] ✅ === 三区：上R1 完成 ===")


# ── 武器检测超时等待 ──

def 等待武器检测(超时秒: float = 30.0) -> bool:
    """
    阻塞等待武器检测节点发现武器。
    通过 ros2 topic echo 监听 /box/center_3d，有消息即表示检测到武器。
    """
    print(f"[{_ts()}] 🔍 等待武器检测（超时 {超时秒:.0f}s）...")
    start = time.time()
    while time.time() - start < 超时秒:
        try:
            result = subprocess.run(
                ["bash", "-c",
                 f"source {ROS2_SETUP_BASH} 2>/dev/null && "
                 f"ros2 topic echo --once --field point /box/center_3d 2>/dev/null"],
                capture_output=True, text=True, timeout=3.0
            )
            output = result.stdout.strip()
            if output and output != "":
                elapsed = time.time() - start
                print(f"[{_ts()}] ✓ 检测到武器！(耗时 {elapsed:.1f}s)")
                return True
        except subprocess.TimeoutExpired:
            pass
        except Exception:
            pass
        time.sleep(0.3)

    print(f"[{_ts()}] ⚠ 武器检测超时 ({超时秒:.0f}s)")
    return False


# ══════════════════════════════════════════════════════════════
# 一区 KFS 二维码/标签扫描
# ══════════════════════════════════════════════════════════════

# 模块级共享：扫描到的 KFS 布局
# 格式: {(row, col): type}  type: -1=空, 1=R1, 2=R2, 3=假方块
# row: 1..4 (1=靠入口侧), col: 1..3 (1=左 2=中 3=右)
_kfs_scanned_layout: Dict[Tuple[int, int], int] = {}


def 扫描KFS信息(超时秒: float = 20.0) -> bool:
    """
    一区扫描二维码/标签获取 KFS 梅花桩布局信息。
    
    扫描结果存入全局 _kfs_scanned_layout，供梅林 KFS 规划器使用。
    实际相机+识别实现待补充，当前为框架。
    
    返回: True=扫描成功, False=超时/失败
    """
    global _kfs_scanned_layout
    print(f"[{_ts()}] 📷 一区扫描 KFS 布局（超时 {超时秒:.0f}s）...")

    # TODO: 实际扫描实现 —— 启动相机 → 识别二维码/tag → 解析布局
    # 预期流程:
    #   1. 启动相机节点（如 airtag_r1 或专用 KFS 扫描节点）
    #   2. 订阅扫描结果话题 /kfs/layout 或 /kfs/scan_result
    #   3. 解析 JSON 格式的布局数据
    #   4. 写入 _kfs_scanned_layout
    #
    # 示例布局格式（与 KFSPlanner.set_blocks 兼容）:
    #   {
    #     (4,1): -1, (4,2): 1,  (4,3): -1,
    #     (3,1): -1, (3,2): 2,  (3,3): -1,
    #     (2,1): -1, (2,2): 2,  (2,3): -1,
    #     (1,1): -1, (1,2): -1, (1,3): 1,
    #   }

    start = time.time()
    while time.time() - start < 超时秒:
        # ── 占位：等待扫描结果 ──
        # 实际实现时替换为:
        #   result = _try_get_scan_result()
        #   if result:
        #       _kfs_scanned_layout = result
        #       return True
        time.sleep(0.5)
        # TODO: 删除下面这行占位代码，替换为实际扫描逻辑
        pass

    print(f"[{_ts()}] ⚠ KFS 扫描超时 ({超时秒:.0f}s)")
    return False


def 获取KFS布局() -> Dict[Tuple[int, int], int]:
    """
    获取扫描到的 KFS 布局，可直接传给 KFSPlanner.set_blocks()。
    
    用法:
        planner = KFSPlanner()
        planner.set_blocks(获取KFS布局())
    """
    global _kfs_scanned_layout
    if _kfs_scanned_layout:
        print(f"[{_ts()}] 📋 KFS 布局: {_kfs_scanned_layout}")
    else:
        print(f"[{_ts()}] ⚠ KFS 布局为空，请先调用 扫描KFS信息()")
    return dict(_kfs_scanned_layout)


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


def _get_current_position() -> Optional[Tuple[float, float, float]]:
    """从 /odin1/odometry 读取当前位姿 (x, y, yaw)，失败返回 None。"""
    yaw = _get_current_yaw()
    cmd = (
        f"source {ROS2_SETUP_BASH} 2>/dev/null && "
        f"ros2 topic echo --once --field pose.pose.position /odin1/odometry 2>/dev/null"
    )
    try:
        result = subprocess.run(
            ["bash", "-c", cmd], capture_output=True, text=True, timeout=3.0
        )
        import re
        nums = re.findall(r'[-]?\d+\.?\d*(?:e[+-]?\d+)?', result.stdout)
        if len(nums) >= 3 and yaw is not None:
            x, y, z = map(float, nums[:3])
            return (x, y, yaw)
    except Exception:
        pass
    return None


def _compute_combo_remaining(
    start_pose: Tuple[float, float, float],
    target_fwd: float, target_lat: float, target_deg: float,
) -> Tuple[float, float, float, float]:
    """根据起始位姿和目标相对移动，计算当前还需移动的 (fwd, lat, deg) 和综合误差。

    Returns: (remaining_fwd, remaining_lat, remaining_deg, total_error)
        total_error = max(position_error_m, yaw_error_deg/30) 归一化综合误差
    """
    cur = _get_current_position()
    if cur is None:
        return (target_fwd, target_lat, target_deg, 999.0)

    sx, sy, syaw = start_pose
    cx, cy, cyaw = cur

    # 期望终点
    expected_x = sx + target_fwd * math.cos(syaw) - target_lat * math.sin(syaw)
    expected_y = sy + target_fwd * math.sin(syaw) + target_lat * math.cos(syaw)
    expected_yaw = _normalize_angle(syaw + math.radians(target_deg))

    # 位置误差 (世界系)
    pos_err = math.hypot(expected_x - cx, expected_y - cy)

    # 角度误差
    yaw_err_deg = abs(math.degrees(_normalize_angle(expected_yaw - cyaw)))

    # 剩余位移 (转到机器人坐标系)
    ex = expected_x - cx
    ey = expected_y - cy
    rem_fwd = ex * math.cos(cyaw) + ey * math.sin(cyaw)
    rem_lat = -ex * math.sin(cyaw) + ey * math.cos(cyaw)
    rem_deg = math.degrees(_normalize_angle(expected_yaw - cyaw))

    # 综合误差（位置1m ≈ 角度30°）
    total_err = max(pos_err, yaw_err_deg / 30.0)
    return (rem_fwd, rem_lat, rem_deg, total_err)


def 旋转并验证(目标角度度: float, 容差度: float = 2.0, 最大重试: int = 3):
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

def 设置速度倍率(倍率: float = 1.0):
    """速度倍率 0.1~5.0x"""
    print(f"[{_ts()}] ⚡ 速度倍率 → {倍率:.1f}x")
    _pub_raw(f'ros2 topic pub --once /r2/speed_scale std_msgs/msg/Float32 '
             f'"{{data: {倍率}}}"')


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
    """先平移（x,y），再旋转（z），分开发送。"""
    parts = []
    if abs(前向米) > 0.01 or abs(左移米) > 0.01:
        dir_forward = "前进" if 前向米 >= 0 else "后退"
        dir_lateral = "左移" if 左移米 >= 0 else "右移"
        parts.append(f"{dir_forward}{abs(前向米):.1f}m" if abs(前向米) > 0.01 else "")
        parts.append(f"{dir_lateral}{abs(左移米):.1f}m" if abs(左移米) > 0.01 else "")
        print(f"[{_ts()}] 🔀 {' + '.join(p for p in parts if p)}")
        _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
                 f'"{{x: {前向米}, y: {左移米}, z: 0.0}}"')
    if abs(旋转度) > 0.01:
        rad = math.radians(旋转度)
        direction = "左转" if 旋转度 >= 0 else "右转"
        print(f"[{_ts()}] 🔄 {direction} {abs(旋转度):.0f}°")
        _pub_raw(f'ros2 topic pub --once /move_relative geometry_msgs/msg/Point '
                 f'"{{x: 0.0, y: 0.0, z: {rad}}}"')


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


def 左移并展开机械臂(左移米: float, 臂动作: int = 5, 目标臂: int = 0):
    """同时发送左移指令和机械臂动作，边移边展。臂动作默认5=准备放入。"""
    direction = "左移" if 左移米 >= 0 else "右移"
    print(f"[{_ts()}] 🔀 {direction}{abs(左移米):.2f}m + 机械臂动作{臂动作}")
    # 三条指令合为一个 shell 命令，后台并发，真正做到同时发出
    cmd = (
        f"ros2 topic pub --once /move_relative geometry_msgs/msg/Point "
        f"\"{{x: 0.0, y: {左移米}, z: 0.0}}\" & "
        f"ros2 topic pub --once /r2/arm_target std_msgs/msg/Int32 \"{{data: {目标臂}}}\" & "
        f"ros2 topic pub --once /r2/arm_cmd std_msgs/msg/Int32 \"{{data: {臂动作}}}\" & "
        "wait"
    )
    _pub_raw(cmd)


def 右移并展开机械臂(右移米: float, 臂动作: int = 5, 目标臂: int = 0):
    """同时发送右移指令和机械臂动作，边移边展。"""
    左移并展开机械臂(-右移米, 臂动作, 目标臂)


def 前进平移并伸臂(前向米: float, 左移米: float, 臂动作: int = 1, 目标臂: int = 0):
    """先前进 → 侧移+伸臂并发 → 平移归位。（不操作攀爬，由调用方控制）"""
    dir_forward = "前进" if 前向米 >= 0 else "后退"
    dir_lateral = "左移" if 左移米 >= 0 else "右移"
    arm_name = {0: "左臂", 1: "右臂"}.get(目标臂, f"臂{目标臂}")
    print(f"[{_ts()}] 🔀 {dir_forward}{abs(前向米):.2f}m → "
          f"{dir_lateral}{abs(左移米):.2f}m+{arm_name}伸臂 → 归位")
    # Step 1: 前进
    if abs(前向米) > 0.01:
        前进(前向米)
        等待前进完成(前向米)
    # Step 2: 侧移+伸臂并发
    if abs(左移米) > 0.01 or 臂动作 != 0:
        cmd = (
            f"ros2 topic pub --once /move_relative geometry_msgs/msg/Point "
            f"\"{{x: 0.0, y: {左移米}, z: 0.0}}\" & "
            f"ros2 topic pub --once /r2/arm_target std_msgs/msg/Int32 \"{{data: {目标臂}}}\" & "
            f"ros2 topic pub --once /r2/arm_cmd std_msgs/msg/Int32 \"{{data: {臂动作}}}\" & "
            "wait"
        )
        _pub_raw(cmd)
        等待秒(2.2)
    # Step 3: 平移归位
    if abs(左移米) > 0.01:
        dir_back = "左移" if -左移米 >= 0 else "右移"
        print(f"  [{_ts()}] ↩ {dir_back}{abs(左移米):.2f}m 归位")
        前进并平移(0.0, -左移米)
        等待前进完成(abs(左移米))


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
        动作   — 0=空闲, 1=绘制KFS 20cm, 2=绘制KFS 40cm, 3=从下方绘制, 4=放入二号位, 6=放下KFS
        目标臂 — 0=左臂(默认), 1=右臂, 2=双臂同步
    示例:
        机械臂(1)         # 左臂绘制 KFS
        机械臂(1, 1)      # 右臂绘制 KFS
        机械臂(6)         # 左臂放下 KFS
        机械臂(0, 2)      # 双臂同时停止
    """
    arm_names = {0: "左臂", 1: "右臂", 2: "双臂"}
    action_names = {0: "空闲", 1: "绘制KFS 20cm", 2: "绘制KFS 40cm", 3: "从下方绘制", 4: "放入二号位", 6: "放下KFS"}
    print(f"[{_ts()}] 🦾 机械臂 [{arm_names.get(目标臂, f'未知({目标臂})')}] → {action_names.get(动作, f'未知({动作})')}")
    _pub_raw(f'ros2 topic pub --once /r2/arm_target std_msgs/msg/Int32 "{{data: {目标臂}}}"')
    _pub_raw(f'ros2 topic pub --once /r2/arm_cmd std_msgs/msg/Int32 "{{data: {动作}}}"')


def 攀爬(指令: int):
    names = {0: "初始20cm", 1: "准备40cm", 2: "上爬20cm", 3: "上爬40cm", 4: "下降20cm",
             5: "武器头夹紧", 6: "武器杆对接", 7: "下降40cm"}
    print(f"[{_ts()}] 🪜 攀爬 → {names.get(指令, f'未知({指令})')}")
    _pub_raw(f'ros2 topic pub --once /r2/climbing_cmd std_msgs/msg/Int32 "{{data: {指令}}}"')


def 武器头夹紧():
    """攀爬机构 → 夹紧武器端头 (CLIMBING_CMD_WEAPON_HEAD_CLAMP_START = 5)"""
    攀爬(5)


def 武器杆对接():
    """攀爬机构 → 对接武器长杆 (CLIMBING_CMD_WEAPON_ROD_DOCK_START = 6)"""
    攀爬(6)


def 夹爪(指令: int):
    names = {0: "夹持角90°", 1: "闭合", 2: "复位0°", 3: "释放", 4: "举臂对接", 5: "调整对接位姿", 6: "启动夹持", 7: "airtag识别位"}
    print(f"[{_ts()}] ✋ 夹爪 → {names.get(指令, f'未知({指令})')}")
    _pub_raw(f'ros2 topic pub --once /r2/clamping_cmd std_msgs/msg/Int32 "{{data: {指令}}}"')


def 下台阶(后距: float = 0.2):
    """下台阶：攀爬下降20cm → 等5s → 前进 → 复位。"""
    print(f"[{_ts()}] 🪜 下台阶: 下降20cm → 后移{后距:.1f}m → 复位")
    攀爬(4)
    等待秒(5.0)
    if abs(后距) > 0.01:
        前进(后距)
        等待前进完成(后距)
    攀爬(0)


def 吸附墙():
    print(f"[{_ts()}] 🧱 吸附到最近墙方向")
    _pub_raw("ros2 topic pub --once /r2/snap_wall std_msgs/msg/Empty")


def 上台阶(前距: float = 0.3, 上爬指令: int = 2, 后距: float = 0.3):
    """上台阶封装：先前进接近 → 攀爬 → 再前进登顶。"""
    names = {2: "上爬20cm", 3: "上爬40cm"}
    print(f"[{_ts()}] 🪜 上台阶: 前移{前距:.1f}m → {names.get(上爬指令, str(上爬指令))} → 后移{后距:.1f}m")
    if 上爬指令 == 3:
        攀爬(1)  # CLIMBING_CMD_PREPARE_40CM — 先准备再前进
    前进(前距)
    等待前进完成(前距)
    攀爬(上爬指令)
    等待秒(5.0)
    if abs(后距) > 0.01:
        前进(后距)
        等待前进完成(后距)


def 上台阶带侧移(前距: float = 0.3, 侧移: float = 0.25, 上爬指令: int = 2,
                   后距: float = 0.3, 目标臂: int = 0, 臂动作: int = 1):
    """上台阶 + 侧移 + 伸臂合并：攀爬后前进+侧移+伸臂一条指令发出。

    等待时间以伸臂 2.2s 为准（前进/侧移时间更短）。
    """
    names = {2: "上爬20cm", 3: "上爬40cm"}
    arm_name = {0: "左臂", 1: "右臂"}.get(目标臂, f"臂{目标臂}")
    dir_name = "右移" if 侧移 > 0 else "左移"
    print(f"[{_ts()}] 🪜 上台阶+侧移+伸臂[{arm_name}]: 前进{前距:.1f}m → "
          f"{names.get(上爬指令, str(上爬指令))} → 前{后距:.1f}m+{dir_name}{abs(侧移):.2f}m+伸臂")
    # 攀爬前：先准备再前进
    if 上爬指令 == 3:
        攀爬(1)  # CLIMBING_CMD_PREPARE_40CM
    前进(前距)
    等待前进完成(前距)
    攀爬(上爬指令)
    等待秒(5.0)
    # 攀爬后：前进+侧移+伸臂一条指令
    if abs(后距) > 0.01 or abs(侧移) > 0.01:
        前进平移并伸臂(后距, 侧移, 臂动作, 目标臂)
        等待秒(2.2)  # 伸臂时间主导，前进/侧移并行完成
    攀爬(0)  # 复位


def 下台阶带侧移(后距: float = 0.2, 侧移: float = 0.25, 目标臂: int = 0, 臂动作: int = 1):
    """下台阶 + 侧移 + 伸臂 + 重置：前进+侧移+伸臂一条指令。"""
    arm_name = {0: "左臂", 1: "右臂"}.get(目标臂, f"臂{目标臂}")
    dir_name = "右移" if 侧移 < 0 else "左移"
    print(f"[{_ts()}] 🪜 下台阶+侧移+伸臂[{arm_name}]: "
          f"前{后距:.1f}m+{dir_name}{abs(侧移):.2f}m+伸臂+重置")
    攀爬(4)
    等待秒(5.0)
    if abs(后距) > 0.01 or abs(侧移) > 0.01:
        前进平移并伸臂(后距, 侧移, 臂动作, 目标臂)
        等待秒(2.2)
    攀爬(0)  # 重置


def 吸KFS_20cm(目标臂: int = 0, 预伸臂: bool = False):
    """吸 KFS（20cm）标准流程。

    步骤1: 抬升 1s（攀爬机构升起）
    步骤2: 伸出 2.2s（机械臂 580mm）—— 若已预伸臂则跳过
    步骤3: 停顿 1s（保证吸上）
    步骤4: 抬升 1s（保持伸出，不收回）

    参数:
        目标臂 — 0=左臂, 1=右臂
        预伸臂 — True 表示机械臂已在上一个动作中预先伸出，跳过步骤1和步骤2
    """
    arm_name = {0: "左臂", 1: "右臂"}.get(目标臂, f"臂{目标臂}")
    print(f"[{_ts()}] 🧲 吸KFS（20cm）[{arm_name}] 开始{' (预伸臂)' if 预伸臂 else ''}...")

    if not 预伸臂:
        # 步骤1: 抬升 1s
        print(f"  [{_ts()}]   步骤1: 抬升 1s")
        攀爬(1)  # CLIMBING_CMD_PREPARE_40CM — 抬升至 40cm 准备位
        等待秒(1.0)

        # 步骤2: 伸出 2.2s（580mm）
        print(f"  [{_ts()}]   步骤2: 伸出 2.2s（580mm）")
        机械臂(1, 目标臂)  # ARM_DRAW_KFS_20cm — 伸出吸取 KFS
        等待秒(2.2)
    else:
        # 预伸臂：机械臂已伸出，跳过抬升
        print(f"  [{_ts()}]   步骤1: 已预伸臂，跳过抬升")
        print(f"  [{_ts()}]   步骤2: 已预伸臂，跳过")

    # 步骤3: 停顿 0.5s 保证吸上
    print(f"  [{_ts()}]   步骤3: 停顿 0.5s（保证吸上）")
    等待秒(0.5)

    # 步骤4: 抬升 1s（保持伸出状态，不收回）
    print(f"  [{_ts()}]   步骤4: 抬升 1s（保持伸出）")
    攀爬(0)  # CLIMBING_CMD_INIT_POSE — 回到初始 20cm 姿态（机械臂保持伸出）
    等待秒(1.0)

    print(f"  [{_ts()}] ✅ 吸KFS（20cm）完成")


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


def 等待前进完成(距离米: float, 额外秒: float = 0.0):
    t = max(0.1, _compute_linear_time(距离米) + 额外秒 - CMD_ADVANCE)
    print(f"[{_ts()}] ⏳ 等待直线移动 ({abs(距离米):.2f}m 估算 {t:.1f}s, 提前{CMD_ADVANCE}s) ...")
    time.sleep(t)


def 等待旋转完成(角度度: float, 额外秒: float = 0.0):
    t = max(0.1, min(5.0, abs(math.radians(角度度)) / AVG_ANGULAR_SPEED + 额外秒) - CMD_ADVANCE)
    print(f"[{_ts()}] ⏳ 等待旋转 ({abs(角度度):.0f}° 估算 {t:.1f}s, 提前{CMD_ADVANCE}s) ...")
    time.sleep(t)


def 等待组合移动完成(前向米: float = 0.0, 左移米: float = 0.0, 旋转度: float = 0.0, 额外秒: float = 0.0):
    """等待组合移动完成，取前进/左移/旋转中估算时间最长者。
    前进/左移使用梯形速度曲线，旋转使用简化的匀速模型。"""
    t_forward = _compute_linear_time(前向米) + 额外秒 if abs(前向米) > 0.01 else 0
    t_lateral = _compute_linear_time(左移米) + 额外秒 if abs(左移米) > 0.01 else 0
    t_angular = abs(math.radians(旋转度)) / AVG_ANGULAR_SPEED + 额外秒 if abs(旋转度) > 0.01 else 0
    t = max(0.1, max(t_forward, t_lateral, t_angular) - CMD_ADVANCE)
    parts = []
    if abs(前向米) > 0.01:
        parts.append(f"前进{abs(前向米):.2f}m")
    if abs(左移米) > 0.01:
        parts.append(f"{'左移' if 左移米 >= 0 else '右移'}{abs(左移米):.2f}m")
    if abs(旋转度) > 0.01:
        parts.append(f"旋转{abs(旋转度):.0f}°")
    print(f"[{_ts()}] ⏳ 等待组合移动 ({' + '.join(parts)} 估算 {t:.1f}s, 提前{CMD_ADVANCE}s) ...")
    time.sleep(t)


def 等待吸附完成():
    # 吸附墙指令已发送，行为树自行收敛，不额外等待
    pass


# ══════════════════════════════════════════════════════════════
# 规划器动作 → ROS2 指令执行器
# ══════════════════════════════════════════════════════════════

def _execute_action(action: dict) -> None:
    """将 kfs_planner 输出的动作字典转为 ROS2 指令并执行。"""
    from bt.kfs_planner import KFSPlanner

    atype = action["type"]
    params = action.get("params", {})

    if atype == "entry_grab":
        kfs = params["kfs"]
        target_arm = params.get("target_arm", 0)  # 0=左臂, 1=右臂
        dh = KFSPlanner.height_at(kfs[0], kfs[1]) - 0
        if dh in (200, 400, -200):
            吸KFS_20cm(target_arm)
        else:
            print(f"  [{_ts()}] ⚠ 入口夹取高度差 {dh}mm 不合法，跳过")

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
            机械臂(1, pre_arm)
        # 先平移再旋转，分开发送
        if abs(fwd) > 0.01 or abs(lat) > 0.01:
            前进并平移(fwd, lat)
            等待前进完成(max(abs(fwd), abs(lat)))
        if abs(deg) > 0.01:
            旋转(deg)
            等待旋转完成(deg)

    elif atype == "climb":
        cmd = params["cmd"]
        pre_arm = params.get("pre_arm")
        grab_lateral = params.get("grab_lateral", 0.0)
        target_arm = pre_arm if pre_arm is not None else 0
        # 上坡: 前移0.3m接近 → 攀爬 → 后移0.3m到中心
        # 下坡: 直接攀爬 → 后移0.3m到中心
        if cmd == 2:
            if abs(grab_lateral) > 0.01:
                上台阶带侧移(前距=0.3, 侧移=grab_lateral, 上爬指令=2, 后距=0.3,
                               目标臂=target_arm)
            elif pre_arm is not None:
                机械臂(1, pre_arm)
                上台阶(前距=0.3, 上爬指令=2, 后距=0.3)
            else:
                上台阶(前距=0.3, 上爬指令=2, 后距=0.3)
        elif cmd == 3:
            if abs(grab_lateral) > 0.01:
                上台阶带侧移(前距=0.3, 侧移=grab_lateral, 上爬指令=3, 后距=0.3,
                               目标臂=target_arm)
            elif pre_arm is not None:
                机械臂(1, pre_arm)
                上台阶(前距=0.3, 上爬指令=3, 后距=0.3)
            else:
                上台阶(前距=0.3, 上爬指令=3, 后距=0.3)
        elif cmd == 4:
            if abs(grab_lateral) > 0.01:
                # 有 pre_arm=夹取前接近（需伸臂），无 pre_arm=夹取后归位（不伸臂）
                arm_act = 1 if pre_arm is not None else 0
                ret_arm = params.get("return_arm", target_arm)
                下台阶带侧移(后距=0.2, 侧移=grab_lateral, 目标臂=ret_arm, 臂动作=arm_act)
            else:
                if pre_arm is not None:
                    机械臂(1, pre_arm)
                下台阶(后距=0.2)

    elif atype == "forward":
        pre_arm = params.get("pre_arm")
        dist = params.get("distance", 1.2)
        if pre_arm is not None:
            机械臂(1, pre_arm)
        前进(dist)
        等待前进完成(dist)

    elif atype == "grab":
        arm_dh = params["delta_mm"]
        target_arm = params.get("target_arm", 0)  # 0=左臂, 1=右臂
        pre_armed = params.get("pre_armed", False)
        lateral_m = params.get("lateral_m", 0.0)  # 夹取前侧向靠近 KFS 的距离
        lateral_handled = params.get("lateral_handled", False)  # 侧移已被前一个攀爬动作合并

        # ── 夹取前侧移靠近 KFS（若未被攀爬合并则单独执行）──
        if abs(lateral_m) > 0.01 and not lateral_handled:
            dir_name = "右移" if lateral_m > 0 else "左移"
            print(f"  [{_ts()}] 🔀 夹取前侧移: {dir_name}{abs(lateral_m):.2f}m")
            前进并平移(0.0, lateral_m)
            等待前进完成(abs(lateral_m))

        # ── 吸 KFS 标准流程（侧移到达后立即执行）──
        吸KFS_20cm(target_arm, 预伸臂=pre_armed)

        # ── 夹取后侧移回到格子中心（若未被下台阶合并则执行）──
        if abs(lateral_m) > 0.01 and not params.get("return_handled", False):
            return_lateral = -lateral_m
            dir_name = "右移" if return_lateral > 0 else "左移"
            print(f"  [{_ts()}] 🔀 夹取后归位: {dir_name}{abs(return_lateral):.2f}m")
            # 归位只需退回侧移量（前向已在攀爬/前进中到达格子中心，不需退回）
            前进并平移(0.0, return_lateral)
            等待前进完成(abs(return_lateral))

    else:
        print(f"  ⚠ 未知动作类型: {atype}，跳过")
