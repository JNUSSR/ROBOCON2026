#!/bin/bash
# R2 宿主机启动脚本（犀牛派 X1，无 Docker）
# 用法: bash start_r2_host.sh
# 路径: /home/aidlux/robocon2026

set -e

PROJECT="/home/aidlux/robocon2026"
ROS2_WS="$PROJECT/R2_ws"
CAM_WS="$PROJECT/cam_berxel"
MODELS="$PROJECT/models"

GREEN='\033[0;32m'; RED='\033[0;31m'; NC='\033[0m'

echo "================================================"
echo "  R2 启动 — 犀牛派 X1 宿主机"
echo "================================================"

# ── 清理 ──
echo "▶ 清理旧进程..."
pkill -f odin_ros_driver 2>/dev/null || true
pkill -f r2_behavior_tree 2>/dev/null || true
pkill -f mission_full 2>/dev/null || true
sleep 1

# ── 环境 ──
source /opt/ros/humble/setup.bash
if [ -f "$ROS2_WS/install/setup.bash" ]; then
    source "$ROS2_WS/install/setup.bash"
fi
export R2_WORKSPACE="$PROJECT"
export LD_LIBRARY_PATH="$CAM_WS/libs:$LD_LIBRARY_PATH"

# ══════════════════════════════════════════════════
#  tmux: 雷达 | 行为树 | 全流程
# ══════════════════════════════════════════════════
SESSION="r2"
tmux kill-session -t $SESSION 2>/dev/null || true

# 窗口 0: 雷达
tmux new-session -d -s $SESSION -n "odin"
tmux send-keys -t $SESSION:odin \
    "source /opt/ros/humble/setup.bash && source $ROS2_WS/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t $SESSION:odin \
    "echo '▶ 启动 Odin1 雷达...'" Enter
tmux send-keys -t $SESSION:odin \
    "ros2 launch odin_ros_driver odin1_minimal.launch.py" Enter

# 窗口 1: 行为树（等雷达就绪）
tmux new-window -t $SESSION -n "behavior"
tmux send-keys -t $SESSION:behavior \
    "source /opt/ros/humble/setup.bash && source $ROS2_WS/install/setup.bash 2>/dev/null" Enter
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
    "source /opt/ros/humble/setup.bash && source $ROS2_WS/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t $SESSION:mission \
    "sleep 10 && python3 $PROJECT/mission_full.py" Enter

tmux attach -t $SESSION
