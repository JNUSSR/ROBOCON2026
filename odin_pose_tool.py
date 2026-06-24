#!/usr/bin/env python3
"""
Odin 重定位位姿保存/恢复工具
============================
用法:
  # 重定位成功后，保存当前位姿：
  python3 odin_pose_tool.py save

  # 启动前，将上次位姿写入 config：
  python3 odin_pose_tool.py load

  # 查看上次保存的位姿：
  python3 odin_pose_tool.py show
"""

import os
import sys
import yaml
import subprocess

POSE_FILE = os.path.expanduser("~/.odin_last_pose.yaml")
CONFIG_FILE = os.path.expanduser("~/connect/R2_ws/src/odin_ros_driver/config/control_command.yaml")


def get_map_to_baselink():
    """通过 tf2_echo 获取 map -> base_link 变换"""
    import subprocess
    import time

    cmd = ["ros2", "run", "tf2_ros", "tf2_echo", "map", "odin1_base_link"]
    try:
        result = subprocess.run(
            cmd, capture_output=True, text=True, timeout=10,
            env={**os.environ, "PYTHONUNBUFFERED": "1"}
        )
        output = result.stdout

        # 解析 tf2_echo 输出
        # At time ... 
        # - Translation: [x, y, z]
        # - Rotation: in Quaternion [qx, qy, qz, qw]
        trans = None
        quat = None
        for line in output.split("\n"):
            if "Translation:" in line:
                parts = line.strip().replace("Translation: [", "").replace("]", "").split(",")
                trans = [float(p.strip()) for p in parts]
            if "in Quaternion" in line:
                parts = line.strip().split("in Quaternion [")[-1].replace("]", "").split(",")
                quat = [float(p.strip()) for p in parts]

        if trans and quat and len(trans) == 3 and len(quat) == 4:
            # custom_init_pos: [x, y, z, qx, qy, qz, qw]
            return trans + quat
    except subprocess.TimeoutExpired:
        pass
    return None


def get_pose_from_odometry():
    """通过 /odin1/odometry topic 获取位姿（odom 帧下）"""
    cmd = ["ros2", "topic", "echo", "/odin1/odometry", "--once", "--field", "pose.pose"]
    try:
        result = subprocess.run(
            cmd, capture_output=True, text=True, timeout=8,
            env={**os.environ, "PYTHONUNBUFFERED": "1"}
        )
        output = result.stdout
        # 解析 position + orientation
        lines = output.strip().split("\n")
        pos = [0.0, 0.0, 0.0]
        ori = [0.0, 0.0, 0.0, 1.0]
        for line in lines:
            line = line.strip()
            if line.startswith("x:") and "position" not in lines[max(0, lines.index(line)-1)]:
                # need smarter parsing
                pass

        # 回退：用更简单的方式
        # 不用 --field，直接看完整输出
        return None
    except:
        return None


def save_pose():
    """保存当前位姿"""
    print("🔍 正在获取当前 map 位姿...")

    # 先检查 map->odom 是否存在（重定位成功的前提）
    check = subprocess.run(
        ["ros2", "run", "tf2_ros", "tf2_echo", "map", "odom"],
        capture_output=True, text=True, timeout=8,
        env={**os.environ, "PYTHONUNBUFFERED": "1"}
    )
    if "Translation" not in check.stdout:
        print("❌ 未检测到 map->odom 变换！请确认重定位已成功。")
        print("   提示: 用 ros2 run tf2_ros tf2_echo map odom 验证")
        sys.exit(1)

    pose = get_map_to_baselink()
    if pose is None:
        print("❌ 无法获取 map->base_link 位姿")
        sys.exit(1)

    data = {
        "custom_init_pos": pose,
        "note": f"位姿: x={pose[0]:.3f} y={pose[1]:.3f} z={pose[2]:.3f} "
                f"qx={pose[3]:.4f} qy={pose[4]:.4f} qz={pose[5]:.4f} qw={pose[6]:.4f}"
    }

    with open(POSE_FILE, "w") as f:
        yaml.dump(data, f, default_flow_style=None)

    print(f"✅ 位姿已保存到 {POSE_FILE}")
    print(f"   位置: ({pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.3f})")


def load_pose():
    """将保存的位姿写入 control_command.yaml"""
    if not os.path.exists(POSE_FILE):
        print(f"⚠️  未找到保存的位姿 ({POSE_FILE})")
        print(f"   将使用默认位姿 [0,0,0,0,0,0,1]（首次启动可能较慢）")
        return

    with open(POSE_FILE, "r") as f:
        data = yaml.safe_load(f)

    pose = data.get("custom_init_pos", [0, 0, 0, 0, 0, 0, 1])

    if not os.path.exists(CONFIG_FILE):
        print(f"❌ 配置文件不存在: {CONFIG_FILE}")
        sys.exit(1)

    with open(CONFIG_FILE, "r") as f:
        content = f.read()

    # 替换 custom_init_pos 行
    import re
    old_pos_str = str(pose)
    # 找到 custom_init_pos 行并替换
    new_pose_str = f"[{pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f}, {pose[3]:.4f}, {pose[4]:.4f}, {pose[5]:.4f}, {pose[6]:.4f}]"
    
    # 使用正则替换
    pattern = r'custom_init_pos:\s*\[[^\]]*\]'
    replacement = f'custom_init_pos: {new_pose_str}'
    
    if not re.search(pattern, content):
        print("❌ 在配置文件中未找到 custom_init_pos")
        sys.exit(1)

    new_content = re.sub(pattern, replacement, content)

    with open(CONFIG_FILE, "w") as f:
        f.write(new_content)

    print(f"✅ 已将位姿写入 {CONFIG_FILE}")
    print(f"   custom_init_pos: {new_pose_str}")
    print(f"   {data.get('note', '')}")


def show_pose():
    """显示上次保存的位姿"""
    if not os.path.exists(POSE_FILE):
        print(f"⚠️  未找到保存的位姿 ({POSE_FILE})")
        return

    with open(POSE_FILE, "r") as f:
        data = yaml.safe_load(f)

    pose = data.get("custom_init_pos", [0, 0, 0, 0, 0, 0, 1])
    print(f"📌 上次保存的位姿:")
    print(f"   位置: x={pose[0]:.3f}  y={pose[1]:.3f}  z={pose[2]:.3f}")
    print(f"   四元数: qx={pose[3]:.4f}  qy={pose[4]:.4f}  qz={pose[5]:.4f}  qw={pose[6]:.4f}")
    print(f"   {data.get('note', '')}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(0)

    cmd = sys.argv[1].lower()

    # 先 source ROS2
    if "ROS_DISTRO" not in os.environ:
        os.environ["AMENT_PREFIX_PATH"] = "/opt/ros/humble"

    if cmd == "save":
        save_pose()
    elif cmd == "load":
        load_pose()
    elif cmd == "show":
        show_pose()
    else:
        print(f"❌ 未知命令: {cmd}")
        print(__doc__)
        sys.exit(1)
