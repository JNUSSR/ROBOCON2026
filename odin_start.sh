#!/bin/bash
# Odin 快速启动脚本（带位姿记忆）
# 用法: bash ~/connect/odin_start.sh

set -e
cd ~/connect/R2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true

echo "================================================"
echo "  Odin 快速启动"
echo "================================================"

# 1. 加载上次位姿（如果有的话）
python3 ~/connect/odin_pose_tool.py load

# 2. 清理旧进程
pkill -f host_sdk_sample 2>/dev/null || true
sleep 0.5

# 3. 启动
echo ""
echo "▶ 启动 Odin..."
ros2 launch odin_ros_driver odin1_minimal.launch.py &

# 4. 等待启动
sleep 12

# 5. 提示验证
echo ""
echo "================================================"
echo "  等待重定位...（可摇晃机器人加速）"
echo ""
echo "  验证重定位成功:"
echo "    ros2 run tf2_ros tf2_echo map odom"
echo ""
echo "  重定位成功后保存位姿:"
echo "    python3 ~/connect/odin_pose_tool.py save"
echo "================================================"
