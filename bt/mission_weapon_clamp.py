#!/usr/bin/env python3
"""
武器头夹取 — 独立行为树脚本
============================
不依赖 r2_behavior_tree.py，直接操控底盘+夹爪完成夹取。

流程:
  检测武器 → 侧移居中(连续10帧稳定) → 前移至35cm → 停稳1秒 → 夹紧

用法:
  sudo docker exec -it r2_odin python3 /workspace/bt/mission_weapon_clamp.py
"""

import math
import sys
import time
import threading

import serial

sys.path.insert(0, '/workspace')
sys.path.insert(0, '/workspace/bt')

from R2_Protocol_V4 import (
    MAVLink,
    CLAMPING_CMD_GRAB,
    CLAMPING_CMD_MOVE_TO_RESET,
    CLAMPING_CMD_RELEASE,
)

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped

PORT = '/dev/ttyTHS1'
BAUD = 115200
TARGET_DEPTH = 0.35          # 目标深度 (m)
CENTER_TOLERANCE = 0.02      # 居中容差 (m)
CENTER_STABLE_FRAMES = 10    # 居中稳定帧数
CONFIRM_DELAY = 1.0          # 停稳延时 (s)
MAX_VY = 0.06                # 最大侧移速度
MAX_VX = 0.10                # 最大前行速度

# ── 全局状态 ──
_state = {
    'wx': 0.0, 'wz': 0.0, 'found': False, 'ts': 0.0,
    'lock': threading.Lock(),
}


def weapon_callback(msg: PointStamped):
    with _state['lock']:
        _state['wx'] = msg.point.x
        _state['wz'] = msg.point.z
        _state['found'] = True
        _state['ts'] = time.monotonic()


def main():
    rclpy.init(args=sys.argv)
    node = Node('mission_weapon_clamp')

    # ROS 订阅
    node.create_subscription(
        PointStamped, '/box/center_3d', weapon_callback, 10
    )
    node.get_logger().info("等待 /box/center_3d ...")

    # 串口
    ser = serial.Serial(PORT, BAUD, timeout=1)
    mav = MAVLink(ser, srcSystem=1, srcComponent=1)
    ser.dtr = True
    ser.rts = False

    def send_vel(vx, vy, vw):
        mav.chassis_velocity_cmd_send(vx, vy, vw)
        ser.flush()

    def send_clamp(cmd, name):
        mav.clamping_cmd_send(cmd)
        ser.flush()
        node.get_logger().info(f"夹爪 → {name}")

    # 等第一帧武器数据
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        with _state['lock']:
            if _state['found'] and (time.monotonic() - _state['ts']) < 1.0:
                break
    node.get_logger().info(f"检测到武器 x={_state['wx']:.3f} z={_state['wz']:.3f}")

    # ── 阶段 1: CENTER ──
    stable = 0
    phase = 'CENTER'
    confirm_start = 0.0
    node.get_logger().info("▶ 侧移居中...")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            with _state['lock']:
                wx = _state['wx']
                wz = _state['wz']
                found = _state['found']
                ts = _state['ts']

            # 数据超时
            if not found or (time.monotonic() - ts) > 1.0:
                node.get_logger().warn("武器目标丢失!", throttle_duration_sec=2.0)
                continue

            # ── CENTER ──
            if phase == 'CENTER':
                if abs(wx) < CENTER_TOLERANCE:
                    stable += 1
                else:
                    stable = 0
                if stable >= CENTER_STABLE_FRAMES:
                    send_vel(0, 0, 0)
                    node.get_logger().info(f"居中稳定 [{stable}] → 前移")
                    phase = 'FORWARD'
                    continue
                vy = max(-MAX_VY, min(MAX_VY, -0.5 * wx))
                send_vel(0, vy, 0)
                continue

            # ── FORWARD ──
            if phase == 'FORWARD':
                if wz <= TARGET_DEPTH:
                    send_vel(0, 0, 0)
                    confirm_start = time.monotonic()
                    node.get_logger().info(f"前移到位 z={wz:.3f} → 停稳延时 {CONFIRM_DELAY}s")
                    phase = 'CONFIRM'
                    continue
                vx = max(0.03, min(MAX_VX, 0.8 * (wz - TARGET_DEPTH)))
                send_vel(vx, 0, 0)
                continue

            # ── CONFIRM ──
            if phase == 'CONFIRM':
                send_vel(0, 0, 0)
                if time.monotonic() - confirm_start >= CONFIRM_DELAY:
                    send_clamp(CLAMPING_CMD_GRAB, 'GRAB')
                    node.get_logger().info("✅ 夹取完成!")
                    break
                continue

        node.get_logger().info("任务结束")
    except KeyboardInterrupt:
        send_vel(0, 0, 0)
        node.get_logger().info("中断")
    finally:
        ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
