# R2 机器人比赛导航系统

> 基于 ROS2 + py_trees 行为树的 R2 机器人自主比赛控制系统，涵盖武馆组装、梅林 KFS 收集、对抗区九宫格三大赛区。

---

## 目录

- [系统架构](#系统架构)
- [目录结构](#目录结构)
- [硬件依赖](#硬件依赖)
- [快速开始](#快速开始)
- [任务脚本](#任务脚本)
- [行为树控制](#行为树控制)
- [Docker 部署](#docker-部署)
- [参考文档](#参考文档)

---

## 系统架构

```
┌──────────────────────────────────────────────────────────┐
│                    mission_*.py                           │
│          (比赛任务脚本，通过 ROS2 Topic 发送指令)            │
└─────────────────────┬────────────────────────────────────┘
                      │ ROS2 Topics
                      ▼
┌──────────────────────────────────────────────────────────┐
│               r2_behavior_tree.py                         │
│           (行为树导航主节点, 20Hz 主循环)                    │
│                                                          │
│  ┌── 串口: /dev/ttyACM0 @ 115200 (MAVLink V4)            │
│  ├── 定位: /odin1/odometry (Odin 雷达 SLAM)               │
│  └── 行为树: py_trees (Sequence / Selector)               │
└─────────────────────┬────────────────────────────────────┘
                      │ MAVLink 串口协议
                      ▼
┌──────────────────────────────────────────────────────────┐
│                 底盘 MCU / 执行器                          │
│     (底盘电机、攀爬机构、机械臂、夹爪、武器对接)              │
└──────────────────────────────────────────────────────────┘
```

### 坐标系约定

右手坐标系：**X→前, Y→左, Z→上**，+Z 旋转为逆时针（左转）。

相机安装位姿（相对 `base_link`）：前 +32cm, 左 +23cm, 高 +83cm。

---

## 目录结构

```
connect/
├── r2_behavior_tree.py          # ★ 行为树导航主节点 (必须最先启动)
├── r2_behavior_tree_groot.xml   # Groot 行为树可视化文件
├── generate_groot_xml.py        # Groot XML 生成工具
├── r2_actions.py                # ★ 共享动作库 (所有任务脚本共用)
│
├── R2Communication.py           # MAVLink 串口通信封装
├── R2_Protocol_V4.py            # MAVLink 协议实现 (V4 双臂)
├── R2_V4.xml                    # MAVLink 协议定义文件 (V4)
│
├── kfs_planner.py               # KFS 梅花桩路径规划器 (BFS)
├── analyze_kfs.py               # KFS 规划分析工具
│
├── mission_wuguan.py            # 赛场一: 武馆组装兵器
├── mission_kfs.py               # 赛场二: 梅林收集 R2 KFS
├── mission_duikang.py           # 赛场三: 对抗区九宫格得分
├── mission_full.py              # 全流程串联脚本
├── mission_script.py            # 通用任务脚本模板
│
├── odin_pose_tool.py            # Odin 重定位位姿保存/恢复工具
│
├── Dockerfile                   # ARM64 Docker 镜像构建
├── deploy.sh                    # 一键构建 + 部署到犀牛派
├── start_r2.sh                  # 综合启动脚本
├── start_r2_host.sh             # 主机启动脚本
├── start_r2_docker.sh           # Docker 内启动脚本
├── start_kfs.sh                 # KFS 相关启动
├── odin_start.sh                # Odin 雷达启动
│
├── 模拟KFS放置和寻路.cpp         # C++ KFS 模拟参考实现
│
├── cam_berxel/                  # Berxel 100R 深度相机模块
├── build/                       # ROS2 构建目录 (berxel_camera_ros2 + cam)
├── install/                     # ROS2 安装目录
├── image/
│   └── cam_in_ex.txt            # 相机外参标定文件
│
└── docs/                        # 参考文档
```

---

## 硬件依赖

| 项目 | 要求 |
|------|------|
| 上位机 | x86_64 Linux (Ubuntu 22.04) / ARM64 (Jetson Nano / RDK X5) |
| 串口 | USB 转串口连接 R2 下位机 (`/dev/ttyACM0`) |
| 雷达 | Odin 激光雷达（SLAM 定位） |
| 深度相机 | Berxel 100R（下台阶检测用，可选） |

---

## 快速开始

### 1. 环境准备

```bash
# ROS2 Humble 系统依赖
sudo apt install -y \
    ros-humble-cv-bridge ros-humble-image-transport \
    ros-humble-pcl-conversions ros-humble-message-filters \
    ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-geometry-msgs

# Python 依赖
pip3 install pyserial numpy opencv-python py_trees

# 编译工具
sudo apt install python3-colcon-common-extensions

# 串口权限
sudo usermod -aG dialout $USER
# 重新登录生效
```

### 2. 编译 ROS2 工作空间

```bash
cd ~/connect
colcon build --symlink-install
source install/setup.bash
```

### 3. 启动 Odin 雷达

```bash
source ~/connect/install/setup.bash
ros2 launch odin_ros_driver odin1_ros2.launch.py
```

### 4. 一键启动

```bash
# 启动行为树 (必须先启动)
python3 ~/connect/r2_behavior_tree.py

# 在另一个终端运行比赛任务
python3 ~/connect/mission_full.py          # 全流程
# 或单独运行某个赛区:
python3 ~/connect/mission_wuguan.py        # 武馆
python3 ~/connect/mission_kfs.py           # 梅林
python3 ~/connect/mission_duikang.py       # 对抗区
```

> 按 `Ctrl+C` 可紧急停止，脚本会自动发送急停指令。

---

## 任务脚本

### 赛场一：武馆（组装兵器）

`mission_wuguan.py` — R1 与 R2 合作组装兵器，流程：

1. 移动到端头架前 + 对准
2. 行为树自动武器检测 → 对准 → 靠近
3. 夹爪拾取端头 → 武器头夹紧
4. 前往组装区 → 武器杆对接
5. 夹爪释放 → 离开武馆前往梅林

### 赛场二：梅林（KFS 收集）

`mission_kfs.py` — 基于 BFS 路径规划器自动收集 2 个 R2 KFS：

- 使用 `kfs_planner.py` 自动规划最优路径
- 支持 4 行 × 3 列梅花桩，6 种高度等级
- 机器人在桩间移动、攀爬、取放 KFS

### 赛场三：对抗区（九宫格得分）

`mission_duikang.py` — 将收集的 R2 KFS 放入九宫格得分：

| 层级 | R1 分数 | R2 分数 |
|------|---------|---------|
| 底层 | 40 分 | 50 分 |
| 中层 | 60 分 | 70 分 |
| 顶层 | 90 分 | 100 分 |

"武术大师"：3 个 KFS 排成竖列/对角线（≥1 个 R2 KFS）→ 立即获胜。

---

## 行为树控制

### ROS2 话题

| 话题 | 消息类型 | 功能 |
|------|----------|------|
| `/move_relative` | `geometry_msgs/Point` | 底盘相对位移 |
| `/r2/arm_cmd` | `std_msgs/Int32` | 机械臂控制 |
| `/r2/climbing_cmd` | `std_msgs/Int32` | 攀爬机构 |
| `/r2/clamping_cmd` | `std_msgs/Int32` | 夹爪机构 |
| `/r2/estop` | `std_msgs/Empty` | 紧急制动 |
| `/r2/stairs_down` | `std_msgs/Empty` | 下台阶自动流程 |

### 手动控制示例

```bash
# 前进 1 米
ros2 topic pub --once /move_relative geometry_msgs/Point "{x: 1.0, y: 0.0, z: 0.0}"

# 左转 90°
ros2 topic pub --once /move_relative geometry_msgs/Point "{x: 0.0, y: 0.0, z: 1.57}"

# 夹爪释放
ros2 topic pub --once /r2/clamping_cmd std_msgs/msg/Int32 "{data: 3}"

# 急停
ros2 topic pub --once /r2/estop std_msgs/msg/Empty "{}"
```

### 动作函数速查 (r2_actions.py)

| 函数 | 说明 |
|------|------|
| `急停()` | 立即制动 |
| `前进(d)` | 前进 d 米（负数=后退） |
| `左移(d)` | 左移 d 米（负数=右移） |
| `旋转(deg)` | 旋转 deg°（正=左转, 负=右转） |
| `组合移动(f,l,r)` | 前进 f + 左移 l + 旋转 r° |
| `机械臂(n,t)` | n=0空闲/1=20cm/2=40cm/3=下方/4=二号位, t=0左/1右/2双 |
| `攀爬(n)` | 0=初始 1=准备 2=上20 3=上40 4=下20 |
| `夹爪(n)` | 0=夹持角 1=闭合 2=复位 3=释放 |
| `武器头夹紧()` | 攀爬机构夹紧武器端头 |
| `武器杆对接()` | 攀爬机构对接武器长杆 |
| `下台阶(f,b)` | 前进 f → 下降20cm → 前进 b |
| `上台阶(f,c,b)` | 前进 f → 上爬 c → 前进 b |
| `吸附墙()` | 旋转到最近的墙方向 |
| `等待秒(s)` | 等待 s 秒 |
| `等待前进完成(d)` | 等待直线移动完成 |

---

## Docker 部署

### 构建镜像

```bash
# 本地 ARM64 构建
docker build -t r2_robot .

# 交叉构建 (x86_64 → ARM64)
docker buildx create --name arm_builder --use
docker buildx build --platform linux/arm64 -t r2_robot --load .
```

### 运行容器

```bash
docker run -it --rm --network host \
    --device /dev/ttyUSB0 \
    --device /dev/video0 \
    -v $(pwd)/R2_ws:/workspace/R2_ws \
    -v $(pwd)/cam_berxel:/workspace/cam_berxel \
    r2_robot
```

### 部署到犀牛派

```bash
bash deploy.sh <犀牛派IP> [用户名]
# 示例:
bash deploy.sh 192.168.149.167 ssr01
```

---

## 参考文档

| 文档 | 内容 |
|------|------|
| `R2_NAVIGATION_STARTUP_GUIDE.md` | 导航系统启动指南（必读） |
| `R2_ROS2_TOPIC_REFERENCE.md` | ROS2 话题控制参考 |
| `R2_BEHAVIOR_TREE_README.md` | 行为树系统完整手册 |
| `README_DEPLOY.md` | 移植部署详细指南 |
| `README_SSH_QUICKSTART.md` | 远程 SSH 快速启动 |

---

## 通讯协议

基于 **MAVLink V4** 自定义协议（`R2_V4.xml`），支持：

- 底盘速度控制（前进/后退/左移/右移/旋转）
- 双臂机械臂控制（取放 KFS、空闲/20cm/40cm/下方/二号位）
- 攀爬机构（初始/准备/上20/上40/下20/下40/武器头夹紧/武器杆对接）
- 夹爪机构（夹持角/闭合/复位/释放/对接/微调）
- 急停制动

---

## 紧急操作

```bash
# 通过话题急停
ros2 topic pub --once /r2/estop std_msgs/msg/Empty "{}"

# 或直接 Ctrl+C 终止行为树 / 任务脚本
```
