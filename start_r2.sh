#!/bin/bash
# R2 启动脚本：雷达 → 等待重定位 → 行为树
# 用法: bash ~/connect/start_r2.sh

set -e

ROS2_WS="$HOME/connect/R2_ws"
SETUP_BASH="$ROS2_WS/install/setup.bash"

# ── 颜色输出 ──
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'

echo "================================================"
echo "  R2 启动 — 雷达 + 行为树"
echo "================================================"

# ══════════════════════════════════════════════════
#  清理旧进程
# ══════════════════════════════════════════════════
echo ""
echo "▶ 清理旧进程..."
pkill -f odin_ros_driver 2>/dev/null || true
pkill -f r2_behavior_tree 2>/dev/null || true
pkill -f host_sdk_sample 2>/dev/null || true
sleep 1

# ══════════════════════════════════════════════════
#  窗口 1: 启动雷达
# ══════════════════════════════════════════════════
echo ""
echo "▶ 窗口 1: 启动 Odin 雷达..."
gnome-terminal --title="Odin 雷达" -- bash -c "
    source /opt/ros/humble/setup.bash
    source $SETUP_BASH 2>/dev/null || true
    cd $ROS2_WS

    # 加载上次保存的位姿
    python3 $HOME/connect/odin_pose_tool.py load 2>/dev/null || true

    # 清理
    pkill -f host_sdk_sample 2>/dev/null || true
    sleep 0.5

    echo '▶ 启动 Odin1 雷达...'
    ros2 launch odin_ros_driver odin1_minimal.launch.py
    exec bash
" &

# ══════════════════════════════════════════════════
#  等待雷达重定位成功
# ══════════════════════════════════════════════════
echo ""
echo "⏳ 等待雷达重定位（检测 /odin1/odometry 数据）..."
echo "   可摇晃机器人加速重定位..."

MAX_WAIT=45
POLL_INTERVAL=2
elapsed=0

while [ $elapsed -lt $MAX_WAIT ]; do
    source /opt/ros/humble/setup.bash 2>/dev/null
    source $SETUP_BASH 2>/dev/null

    # 尝试读取 /odin1/odometry，有数据 = 重定位成功
    if ros2 topic echo --once /odin1/odometry --timeout 3 2>/dev/null | grep -q "pose"; then
        echo ""
        echo -e "${GREEN}✓ 雷达重定位成功！(耗时 ${elapsed}s)${NC}"

        # 保存位姿供下次快速启动
        python3 "$HOME/connect/odin_pose_tool.py" save 2>/dev/null || true
        break
    fi

    sleep $POLL_INTERVAL
    elapsed=$((elapsed + POLL_INTERVAL))
    echo -ne "\r  等待中... ${elapsed}s / ${MAX_WAIT}s"
done

if [ $elapsed -ge $MAX_WAIT ]; then
    echo ""
    echo -e "${RED}❌ 雷达重定位超时 (${MAX_WAIT}s)，请检查雷达连接${NC}"
    echo "   确认后按 Enter 继续..."
    read
fi

# ══════════════════════════════════════════════════
#  窗口 2: 启动行为树
# ══════════════════════════════════════════════════
echo ""
echo -e "${GREEN}▶ 窗口 2: 启动行为树...${NC}"
sleep 1

gnome-terminal --title="R2 行为树" -- bash -c "
    source /opt/ros/humble/setup.bash
    source $SETUP_BASH 2>/dev/null || true
    echo '▶ 启动行为树 (r2_behavior_tree.py)...'
    python3 $HOME/connect/r2_behavior_tree.py
    exec bash
" &

# ══════════════════════════════════════════════════
#  等待行为树就绪
# ══════════════════════════════════════════════════
echo ""
echo "⏳ 等待行为树就绪（检测 r2_behavior_tree 节点）..."

BT_MAX_WAIT=15
bt_elapsed=0

while [ $bt_elapsed -lt $BT_MAX_WAIT ]; do
    source /opt/ros/humble/setup.bash 2>/dev/null
    source $SETUP_BASH 2>/dev/null

    if ros2 node list 2>/dev/null | grep -q "r2_behavior_tree"; then
        echo -e "${GREEN}✓ 行为树就绪 (耗时 ${bt_elapsed}s)${NC}"
        break
    fi

    sleep 1
    bt_elapsed=$((bt_elapsed + 1))
done

if [ $bt_elapsed -ge $BT_MAX_WAIT ]; then
    echo -e "${RED}⚠ 行为树未检测到，继续启动全流程...${NC}"
fi

# ══════════════════════════════════════════════════
#  窗口 3: 启动全流程
# ══════════════════════════════════════════════════
echo ""
echo -e "${GREEN}▶ 窗口 3: 启动全流程 (mission_full.py)...${NC}"
sleep 1

gnome-terminal --title="R2 全流程" -- bash -c "
    source /opt/ros/humble/setup.bash
    source $SETUP_BASH 2>/dev/null || true
    echo '▶ 全流程: 武馆 → 梅林 → 对抗区'
    python3 $HOME/connect/mission_full.py
    exec bash
" &

echo ""
echo "================================================"
echo -e "  ${GREEN}✓ 启动完成${NC}"
echo ""
echo "  雷达:    窗口 'Odin 雷达'"
echo "  行为树:  窗口 'R2 行为树'"
echo "  全流程:  窗口 'R2 全流程'"
echo "================================================"
