import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
import cv2
import numpy as np
from ultralytics import YOLO
import message_filters

# 首先到达预设位置，启动weapon.launch.py

class BoxCenter3DNode(Node):
    def __init__(self):
        super().__init__('box_center_3d')
        self.bridge = CvBridge()

        # 检测参数
        self.declare_parameter('conf_threshold', 0.1)
        self.declare_parameter('box_depth_ratio', 0.6)
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.box_depth_ratio = self.get_parameter('box_depth_ratio').value

        # 相机内参
        self.fx = self.fy = self.cx = self.cy = None
        self.camera_info_received = False

        # 加载YOLO
        self.get_logger().info("Loading YOLO model...")
        self.model = YOLO(os.environ.get("WEAPON_MODEL_PATH", "/workspace/models/weapon.engine"), task='detect')
        self.get_logger().info("YOLO model loaded.")

        # 发布器
        self.pub_vis = self.create_publisher(Image, '/camera/result/image_raw', 10)
        self.pub_center_3d = self.create_publisher(PointStamped, '/box/center_3d', 10)
        self.pub_center_pixels = self.create_publisher(Float32MultiArray, '/box/center_pixels', 10)

        # 图像同步订阅
        self.sub_rgb = message_filters.Subscriber(self, Image, '/color/color_raw', qos_profile=qos_profile_sensor_data)
        self.sub_depth = message_filters.Subscriber(self, Image, '/depth/depth_raw', qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.sub_rgb, self.sub_depth], 10, 0.05)
        self.sync.registerCallback(self.synced_callback)

        # 相机内参订阅
        self.sub_camera_info = self.create_subscription(CameraInfo, '/color/camera_info', self.camera_info_callback, 10)

        self.get_logger().info('节点启动（纯检测模式，无 MAVLink）')
        self.get_logger().info('Waiting for camera info...')

    def camera_info_callback(self, msg: CameraInfo):
        if not self.camera_info_received:
            self.fx = msg.k[0]
            self.fy = msg.k[4]
            self.cx = msg.k[2]
            self.cy = msg.k[5]
            self.camera_info_received = True
            self.get_logger().info(f'相机内参: fx={self.fx:.0f}, fy={self.fy:.0f}')

    def get_median_depth_in_box(self, depth_img, x1, y1, x2, y2, sample_step=2):
        h, w = depth_img.shape
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w-1, x2), min(h-1, y2)
        roi = depth_img[y1:y2, x1:x2]
        roi_sampled = roi[::sample_step, ::sample_step]
        valid_depths = roi_sampled[(roi_sampled > 0) & (roi_sampled < 10000)]
        return int(np.median(valid_depths)) if len(valid_depths) > 0 else 0

    def synced_callback(self, rgb_msg: Image, depth_msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            depth_img = self.bridge.imgmsg_to_cv2(depth_msg, '16UC1')
        except Exception as e:
            self.get_logger().error(f'图像转换错误: {e}')
            return

        if not self.camera_info_received:
            return

        # YOLO推理
        results = self.model(cv_img, imgsz=640, conf=self.conf_threshold)
        annotated = results[0].plot()
        boxes = results[0].boxes
        valid_targets = []

        if boxes is not None and len(boxes) > 0:
            for i, box in enumerate(boxes):
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])

                # 过滤类别
                if cls_id != 0:
                    continue

                # 计算中心+深度
                cx = (x1 + x2) / 2
                cy = (y1 + y2) / 2
                depth_mm = self.get_median_depth_in_box(depth_img, int(x1), int(y1), int(x2), int(y2))
                if depth_mm <= 0:
                    continue

                # 3D坐标计算
                depth_m = depth_mm / 1000.0
                X = (cx - self.cx) * depth_m / self.fx
                Y = (cy - self.cy) * depth_m / self.fy
                Z = depth_m

                # 体心修正
                w = (x2 - x1) * depth_m / self.fx
                Zc = Z + w * self.box_depth_ratio / 2
                Xc = (cx - self.cx) * Zc / self.fx
                Yc = (cy - self.cy) * Zc / self.fy

                valid_targets.append({"x": Xc, "y": Yc, "z": Zc, "cx": cx, "cy": cy})

                # 可视化
                cv2.circle(annotated, (int(cx), int(cy)), 5, (0,0,255), -1)

        # ====================== 筛选：最左侧目标（X最小） ======================
        if len(valid_targets) > 0:
            target = min(valid_targets, key=lambda t: t["x"])
            x, y, z = target["x"], target["y"], target["z"]

            # 发布3D坐标 → 行为树通过订阅 /box/center_3d 获取
            msg = PointStamped()
            msg.header = rgb_msg.header
            msg.point.x = x
            msg.point.y = y
            msg.point.z = z
            self.pub_center_3d.publish(msg)

            # 日志
            self.get_logger().info(f"Box 0: Center=({x:.3f}, {y:.3f}, {z:.3f})m")

        # 发布图像
        vis = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        vis.header = rgb_msg.header
        self.pub_vis.publish(vis)

def main(args=None):
    rclpy.init(args=args)
    node = BoxCenter3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

