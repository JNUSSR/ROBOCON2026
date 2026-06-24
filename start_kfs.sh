#!/bin/bash
# R2 启动脚本：雷达 → 等待重定位 → 行为树 → mission_kfs
# 单独测试梅林时使用
# 用法: bash ~/connect/start_kfs.sh

set -e

ROS2_WS="$HOME/connect/R2_ws"
SETUP_BASH="$ROS2_WS/install/setup.bash"

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'

echo "================================================"
echo "  R2 启动 — 雷达 + 行为树 + 梅林"
echo "================================================"

# ── 清理 ──
echo ""
echo "▶ 清理旧进程..."
pkill -f odin_ros_driver 2>/dev/null || true
pkill -f r2_behavior_tree 2>/dev/null || true
pkill -f host_sdk_sample 2>/dev/null || true
sleep 1

# ══════════════════════════════════════════════════
#  窗口 1: 雷达
# ══════════════════════════════════════════════════
echo ""
echo "▶ 窗口 1: 启动 Odin 雷达..."
gnome-terminal --title="Odin 雷达" -- bash -c "
    source /opt/ros/humble/setup.bash
    source $SETUP_BASH 2>/dev/null || true
    cd $ROS2_WS
    python3 $HOME/connect/odin_pose_tool.py load 2>/dev/null || true
    pkill -f host_sdk_sample 2>/dev/null || true
    sleep 0.5
    echo '▶ 启动 Odin1 雷达...'
    ros2 launch odin_ros_driver odin1_minimal.launch.py
    exec bash
" &

# ── 等待重定位 ──
echo ""
echo "⏳ 等待雷达重定位..."

MAX_WAIT=45
POLL_INTERVAL=2
elapsed=0

while [ $elapsed -lt $MAX_WAIT ]; do
    source /opt/ros/humble/setup.bash 2>/dev/null
    source $SETUP_BASH 2>/dev/null
    if ros2 topic echo --once /odin1/odometry --timeout 3 2>/dev/null | grep -q "pose"; then
        echo ""
        echo -e "${GREEN}✓ 雷达重定位成功！(耗时 ${elapsed}s)${NC}"
        python3 "$HOME/connect/odin_pose_tool.py" save 2>/dev/null || true
        break
    fi
    sleep $POLL_INTERVAL
    elapsed=$((elapsed + POLL_INTERVAL))
    echo -ne "\r  等待中... ${elapsed}s / ${MAX_WAIT}s"
done

if [ $elapsed -ge $MAX_WAIT ]; then
    echo ""
    echo -e "${RED}❌ 雷达重定位超时，按 Enter 继续...${NC}"
    read
fi

# ══════════════════════════════════════════════════
#  窗口 2: 行为树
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

# ── 等待行为树就绪 ──
echo ""
echo "⏳ 等待行为树就绪..."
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
    echo -e "${RED}⚠ 行为树未检测到，继续启动梅林...${NC}"
fi

# ══════════════════════════════════════════════════
#  窗口 3: 梅林
# ══════════════════════════════════════════════════
echo ""
echo -e "${GREEN}▶ 窗口 3: 启动梅林 (mission_kfs.py)...${NC}"
sleep 1

gnome-terminal --title="R2 梅林" -- bash -c "
    source /opt/ros/humble/setup.bash
    source $SETUP_BASH 2>/dev/null || true
    echo '▶ 梅林: 收集 2 个 R2 KFS'
    python3 $HOME/connect/mission_kfs.py
    exec bash
" &

echo ""
echo "================================================"
echo -e "  ${GREEN}✓ 启动完成${NC}"
echo ""
echo "  雷达:    窗口 'Odin 雷达'"
echo "  行为树:  窗口 'R2 行为树'"
echo "  梅林:    窗口 'R2 梅林'"
echo "================================================"
