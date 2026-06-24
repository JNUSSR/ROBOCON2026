#!/bin/bash
# R2 一键构建 + 部署到犀牛派
# 用法: bash deploy.sh <犀牛派IP>
# 示例: bash deploy.sh 192.168.1.100

set -e

if [ -z "$1" ]; then
    echo "用法: bash deploy.sh <犀牛派IP>"
    echo "示例: bash deploy.sh 192.168.1.100"
    exit 1
fi

TARGET_IP="$1"
TARGET_USER="${2:-user}"
IMAGE_NAME="r2_robot"
TAR_FILE="${IMAGE_NAME}.tar.gz"

GREEN='\033[0;32m'; NC='\033[0m'

echo "================================================"
echo "  R2 构建 & 部署 → $TARGET_USER@$TARGET_IP"
echo "================================================"

# ══════════════════════════════════════════════════
#  1. 设置 buildx（仅首次）
# ══════════════════════════════════════════════════
if ! docker buildx ls | grep -q arm_builder; then
    echo "▶ 创建 ARM64 buildx builder..."
    docker buildx create --name arm_builder --use
fi

# ══════════════════════════════════════════════════
#  2. 交叉构建 ARM64 镜像
# ══════════════════════════════════════════════════
echo "▶ 构建 ARM64 镜像..."
docker buildx build --platform linux/arm64 -t "$IMAGE_NAME" --load .

# ══════════════════════════════════════════════════
#  3. 导出镜像
# ══════════════════════════════════════════════════
echo "▶ 导出镜像..."
docker save "$IMAGE_NAME" | gzip > "$TAR_FILE"
echo "  $TAR_FILE ($(du -h $TAR_FILE | cut -f1))"

# ══════════════════════════════════════════════════
#  4. 传输到犀牛派
# ══════════════════════════════════════════════════
echo "▶ 传输到 $TARGET_USER@$TARGET_IP ..."
scp "$TAR_FILE" "$TARGET_USER@$TARGET_IP:~/"

# ══════════════════════════════════════════════════
#  5. 犀牛派上加载 & 运行
# ══════════════════════════════════════════════════
echo "▶ 犀牛派上加载镜像..."
ssh "$TARGET_USER@$TARGET_IP" "
    docker load < ~/$TAR_FILE
    rm ~/$TAR_FILE
    echo ''
    echo '========================================'
    echo '  镜像已加载，运行命令:'
    echo '  docker run -it --rm \'
    echo '      --network host \'
    echo '      --device /dev/ttyUSB0 \'
    echo '      --device /dev/ttyUSB1 \'
    echo '      --device /dev/video0 \'    echo '      --device /dev/video1 \'
    echo '      -v ~/connect/R2_ws:/workspace/R2_ws \'
    echo '      -v ~/connect/cam_berxel:/workspace/cam_berxel \'    echo '      -v ~/models:/workspace/models \'
    echo '      $IMAGE_NAME'
    echo '========================================'
"

echo ""
echo -e "${GREEN}✓ 部署完成${NC}"
echo ""
echo "  现在 SSH 到犀牛派运行:"
echo "    ssh $TARGET_USER@$TARGET_IP"
echo "    docker run -it --rm --network host --device /dev/ttyUSB0 r2_robot"
