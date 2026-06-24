# R2 机器人 — Docker 镜像 (ARM64)
# 构建: docker build -t r2_robot .
# 运行: docker run -it --rm --network host \
#         --device /dev/ttyUSB0 --device /dev/video0 \
#         -v $(pwd)/R2_ws:/workspace/R2_ws \
#         -v $(pwd)/cam_berxel:/workspace/cam_berxel \
#         -v $(pwd)/models:/workspace/models \
#         r2_robot

FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV WORKSPACE=/workspace
ENV R2_WORKSPACE=/workspace

# ── 系统依赖 ──
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-opencv \
    tmux \
    udev \
    usbutils \
    net-tools \
    iputils-ping \
    && rm -rf /var/lib/apt/lists/*

# ── Python 依赖 ──
RUN pip3 install --no-cache-dir \
    ultralytics \
    py_trees \
    pyserial \
    numpy \
    opencv-python

# ── ROS2 编译依赖 + 运行依赖 ──
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-tf2-ros \
    ros-humble-cv-bridge \
    ros-humble-message-filters \
    ros-humble-nav-msgs \
    ros-humble-geometry-msgs \
    ros-humble-ros2launch \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# ── 相机 SDK 库路径 ──
ENV LD_LIBRARY_PATH=/workspace/cam_berxel/libs:${LD_LIBRARY_PATH}

# ── 脚本 ──
COPY *.py *.sh *.xml *.md /workspace/

# ── 模型占位 ──
RUN mkdir -p /workspace/models

WORKDIR /workspace
CMD ["bash", "start_r2_docker.sh"]
