#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
import cv2
import numpy as np
from ultralytics import YOLO
import os

# ---------- 节点 ----------
class RgbCenterNode(Node):
    def __init__(self):
        super().__init__('center1')
        self.bridge = CvBridge()

        time.sleep(3)

        # 参数
        self.declare_parameter('cross_size', 15)
        self.cross_size = self.get_parameter('cross_size').value

        # YOLO-OBB TensorRT 引擎
        self.get_logger().info("Loading YOLOv8-OBB TensorRT engine...")
        # 注意：task='detect' 对于OBB应该用 task='obb'
        self.model = YOLO(os.environ.get("WEAPON_MODEL_PATH_OBB", "/workspace/models/3.engine"), task='detect')
        self.get_logger().info("YOLO engine loaded.")
        
        # 发布
        self.pub_vis = self.create_publisher(Image, '/camera/result/image_raw', 10)
        self.pub_dist = self.create_publisher(Int32, '/camera/center_distance', 10)

        # 订阅
        self.sub_rgb = self.create_subscription(
            Image,
            '/color/color_raw',
            self.rgb_callback,
            qos_profile_sensor_data)
        
        self.sub_depth = self.create_subscription(
            Image, '/depth/depth_raw',
            self.depth_callback, qos_profile_sensor_data)

        self.latest_depth = None  # 缓存最新深度图
        self.depth_timestamp = None  # 记录深度图时间戳，用于同步
        self.get_logger().info('RGB center + YOLO-OBB node started.')

    # ---------- 回调 ----------
    def depth_callback(self, msg: Image):
        """深度图回调：转换并缓存深度图，同时记录时间戳"""
        try:
            # 16UC1格式的深度图，值的单位通常是毫米(mm)
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, '16UC1')
            self.depth_timestamp = msg.header.stamp
            self.get_logger().debug("Depth image updated")
        except Exception as e:
            self.get_logger().error(f'cv_bridge depth error: {e}')
            self.latest_depth = None

    def rgb_callback(self, msg: Image):
        """RGB图回调：YOLO识别+深度获取+结果发布"""
        # 1. 检查深度图是否有效
        if self.latest_depth is None:
            self.get_logger().warn("No depth image received yet")
            return

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge rgb error: {e}')
            return

        h, w = cv_img.shape[:2]

        # 2. YOLO-OBB 推理
        results = self.model(cv_img, imgsz=640, conf=0.5)
        annotated = results[0].plot()  # 带旋转框 + 标签

        # 3. 处理OBB结果，获取目标深度
        obb = results[0].obb
        if obb is not None and len(obb) > 0:  # 确保有识别结果
            # 提取OBB结果：中心坐标、置信度、类别ID
            centers = obb.xywhr[..., :2].cpu().numpy().astype(int)
            confs = obb.conf.cpu().numpy()
            cls_ids = obb.cls.cpu().numpy().astype(int)

            # 遍历所有识别到的目标
            for idx, ((cx, cy), conf, cid) in enumerate(zip(centers, confs, cls_ids)):
                # 过滤低置信度和非目标类别（cid==0根据你的数据集调整）
                if conf < 0.5 or cid != 0:
                    continue
                
                # 4. 边界检查：确保坐标在图像范围内
                cx = np.clip(cx, 0, w - 1)
                cy = np.clip(cy, 0, h - 1)
                
                # 5. 获取目标中心的深度值
                # latest_depth是16位无符号整数数组，值为毫米
                depth_mm = int(self.latest_depth[cy, cx])
                
                # 6. 过滤无效深度（0通常表示无数据）
                if depth_mm == True:
                    # 在图像上绘制深度信息
                    text = f"ID{idx}: {depth_mm} mm"
                    cv2.putText(annotated, text, (cx, cy - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    # 绘制中心十字线，方便可视化
                    cv2.line(annotated, (cx-10, cy), (cx+10, cy), (0, 255, 0), 2)
                    cv2.line(annotated, (cx, cy-10), (cx, cy+10), (0, 255, 0), 2)
                    
                    # 发布深度值
                    dist_msg = Int32()
                    dist_msg.data = depth_mm
                    self.pub_dist.publish(dist_msg)
                    self.get_logger().info(f"Published distance: {depth_mm} mm for target ({cx}, {cy})")
                else:
                    self.get_logger().warn(f"Invalid depth (0) at target center ({cx}, {cy})")
        else:
            self.get_logger().debug("No valid OBB targets detected")

        # 7. 发布可视化图像
        vis_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        vis_msg.header = msg.header  # 继承RGB图的header信息
        self.pub_vis.publish(vis_msg)

# ------------------- main -------------------
def main(args=None):
    rclpy.init(args=args)
    node = RgbCenterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
