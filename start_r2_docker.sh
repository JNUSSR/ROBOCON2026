#!/bin/bash
# R2 Docker 启动脚本（tmux 分窗，无桌面环境）
# 用法: bash start_r2_docker.sh

set -e

ROS2_WS="/workspace/R2_ws"
SETUP_BASH="$ROS2_WS/install/setup.bash"
CAM_WS="/workspace/cam_berxel"
PROJECT="/workspace"

GREEN='\033[0;32m'; YELLOW='\033[1;33m'; RED='\033[0;31m'; NC='\033[0m'

echo "================================================"
echo "  R2 启动 — Docker tmux 模式"
echo "================================================"

# ── 清理 ──
echo "▶ 清理旧进程..."
pkill -f odin_ros_driver 2>/dev/null || true
pkill -f r2_behavior_tree 2>/dev/null || true
pkill -f mission_full 2>/dev/null || true
pkill -f host_sdk_sample 2>/dev/null || true
sleep 1

# ── 环境检查 ──
if [ ! -f "$SETUP_BASH" ]; then
    echo -e "${RED}❌ ROS2 工作空间未找到: $SETUP_BASH${NC}"
    echo "   请先挂载 R2_ws: -v ~/connect/R2_ws:/workspace/R2_ws"
    exit 1
fi

# ── 相机 SDK 环境 ──
if [ -d "$CAM_WS/libs" ]; then
    export LD_LIBRARY_PATH="$CAM_WS/libs:$LD_LIBRARY_PATH"
    echo "✓ 相机 SDK 已加载"
fi

source /opt/ros/humble/setup.bash
source $SETUP_BASH 2>/dev/null || echo "⚠ setup.bash 加载失败，尝试 colcon build 后再运行"

# ══════════════════════════════════════════════════
#  tmux 会话: 雷达 | 行为树 | 全流程
# ══════════════════════════════════════════════════
SESSION="r2"
tmux kill-session -t $SESSION 2>/dev/null || true

# 窗口 0: 雷达
tmux new-session -d -s $SESSION -n "odin"
tmux send-keys -t $SESSION:odin \
    "source /opt/ros/humble/setup.bash && source $SETUP_BASH" Enter
tmux send-keys -t $SESSION:odin \
    "echo '▶ 启动 Odin1 雷达...'" Enter
tmux send-keys -t $SESSION:odin \
    "ros2 launch odin_ros_driver odin1_minimal.launch.py" Enter

# 窗口 1: 行为树（等雷达就绪）
tmux new-window -t $SESSION -n "behavior"
tmux send-keys -t $SESSION:behavior \
    "source /opt/ros/humble/setup.bash && source $SETUP_BASH" Enter
tmux send-keys -t $SESSION:behavior \
    "echo '⏳ 等待雷达重定位...'" Enter
tmux send-keys -t $SESSION:behavior \
    "for i in \$(seq 1 45); do" Enter
tmux send-keys -t $SESSION:behavior \
    "  if ros2 topic echo --once /odin1/odometry --timeout 3 2>/dev/null | grep -q pose; then" Enter
tmux send-keys -t $SESSION:behavior \
    "    echo '✓ 雷达就绪'; break; fi" Enter
tmux send-keys -t $SESSION:behavior \
    "  sleep 1; echo \"等待 \${i}s/45s\"" Enter
tmux send-keys -t $SESSION:behavior \
    "done" Enter
tmux send-keys -t $SESSION:behavior \
    "python3 $PROJECT/r2_behavior_tree.py" Enter

# 窗口 2: 全流程（等行为树就绪）
tmux new-window -t $SESSION -n "mission"
tmux send-keys -t $SESSION:mission \
    "source /opt/ros/humble/setup.bash && source $SETUP_BASH" Enter
tmux send-keys -t $SESSION:mission \
    "sleep 10 && python3 $PROJECT/mission_full.py" Enter

tmux attach -t $SESSION
