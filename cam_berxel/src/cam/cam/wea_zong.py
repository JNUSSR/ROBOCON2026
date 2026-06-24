import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge, CvBridgeError
import message_filters
from rclpy.qos import qos_profile_sensor_data
from ultralytics import YOLO

# 导入原生V3.py，不修改V3任何代码
from V3 import MavLinkController

class BoxCenter3DNode(Node):
    def __init__(self):
        super().__init__('box_center_3d')
        self.get_logger().info("3D目标检测节点启动 | 适配原生V3.py MAVLink")

        # 参数配置
        self.declare_parameter('conf_threshold', 0.5)
        self.conf_threshold = self.get_parameter('conf_threshold').value

        # 相机内参初始化
        self.fx = self.fy = self.cx = self.cy = None
        self.camera_info_received = False

        # 模型与图像转换
        self.model = YOLO("/home/ssr01/yolo/ultralytics-main/model/weapon.engine", task='detect')
        self.bridge = CvBridge()

        # 初始化原生V3的MAVLink连接（完全使用V3原有逻辑）
        try:
            self.mav = MavLinkController(connection_string="/dev/ttyUSB0", baudrate=57600)
            self.mav_connected = True
            self.get_logger().info("MAVLink 连接成功")
        except Exception as e:
            self.get_logger().error(f"MAVLink连接失败: {e}")
            self.mav_connected = False

        # ROS2 发布器
        self.pub_vis = self.create_publisher(Image, '/camera/result/image_raw', 10)
        self.pub_center_3d = self.create_publisher(PointStamped, '/box/center_3d', 10)
        self.pub_center_pixels = self.create_publisher(Float32MultiArray, '/box/center_pixels', 10)

        # 图像同步订阅
        self.sub_rgb = message_filters.Subscriber(self, Image, '/color/color_raw', qos_profile=qos_profile_sensor_data)
        self.sub_depth = message_filters.Subscriber(self, Image, '/depth/depth_raw', qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.sub_rgb, self.sub_depth], queue_size=10, slop=0.05)
        self.sync.registerCallback(self.synced_callback)

        # 相机内参订阅
        self.sub_camera_info = self.create_subscription(CameraInfo, '/color/camera_info', self.camera_info_callback, 10)

    def camera_info_callback(self, msg: CameraInfo):
        """接收相机内参（原生逻辑不变）"""
        if not self.camera_info_received:
            self.fx = msg.k[0]
            self.fy = msg.k[4]
            self.cx = msg.k[2]
            self.cy = msg.k[5]
            self.camera_info_received = True
            self.get_logger().info("相机内参已接收")

    def get_median_depth_in_box(self, depth_img, x1, y1, x2, y2, sample_step=2):
    """框内中值深度滤波（修复变量未定义+采样逻辑）"""
        h, w = depth_img.shape
        x1 = max(0, int(x1))
        y1 = max(0, int(y1))
        x2 = min(w, int(x2))
        y2 = min(h, int(y2))
    
    # 第一步：截取ROI（修复未定义roi）
        roi = depth_img[y1:y2, x1:x2]
    # 第二步：采样（使用采样后的roi_sampled）
        roi_sampled = roi[::sample_step, ::sample_step]
    # 第三步：筛选有效深度（使用采样后的roi）
        valid_depths = roi_sampled[(roi_sampled > 0) & (roi_sampled < 10000)]
        return int(np.median(valid_depths)) if len(valid_depths) > 0 else 0
    # ====================== 核心控制逻辑（重点修改）======================
    def send_control_commands(self, z: float, x: float):
        """
        严格调用V3原生函数：
        1. chassis_velocity_cmd_send 参数规则：
           - 第一个数字 = wea.py的Z（深度距离）
           - 第二个数字 = wea.py的X（左右偏移）
           - 第三个数字 = 固定为0
        2. 判断条件：第二个参数(vy=x) ∈ (-0.01, 0.01) → 发送 clamping_cmd_send(6)
        """
        if not self.mav_connected:
            return

        # 1. 调用V3原生底盘速度指令，参数为 (Z, X, 0)
        vx = z  # 第一个参数 = Z（深度）
        vy = x  # 第二个参数 = X（左右）
        vw = 0.0 # 第三个参数固定为0
        self.mav.chassis_velocity_cmd_send(vx, vy, vw)
        self.get_logger().info(f" (Z={vx:.3f}, X={vy:.3f}, 0)")

        # 2. 判断条件：vy(x) 在 -0.01 到 0.01 之间
        if target_detected and -0.01 < x < 0.01:
            # 调用V3原生夹紧函数，发送 6
            self.mav.clamping_cmd_send(6)
            self.get_logger().info(f"vy(X)={vy:.3f} ∈ (-0.01, 0.01)")

    # ====================== 主回调逻辑（适配修改）======================
    def synced_callback(self, rgb_msg: Image, depth_msg: Image):
        if not self.camera_info_received:
            self.get_logger().warn_throttle(5.0, "等待相机内参...")
            return

        # 图像格式转换
        try:
            cv_img = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            depth_img = self.bridge.imgmsg_to_cv2(depth_msg, '16UC1')
        except CvBridgeError as e:
            self.get_logger().error(f"图像转换失败: {e}")
            return

        # YOLO 目标检测
        results = self.model(cv_img, imgsz=640, conf=self.conf_threshold)
        annotated = results[0].plot()
        target_detected = False
        target_z = 0.0  # 存储目标Z（深度）
        target_x = 0.0  # 存储目标X（左右）

        # 解析检测框
        boxes = results[0].boxes
        if boxes is not None and len(boxes) > 0:
            for box in boxes:
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                cls_id = int(box.cls[0])
                if cls_id != 0:
                    continue  # 只处理指定类别

                target_detected = True
                # 计算2D中心
                center_x = (x1 + x2) / 2
                center_y = (y1 + y2) / 2

                # 获取中值深度
                depth_mm = self.get_median_depth_in_box(depth_img, x1, y1, x2, y2)
                if depth_mm == 0:
                    continue

                # 3D坐标计算（与wea.py一致）
                depth_m = depth_mm / 1000.0
                X = (center_x - self.cx) * depth_m / self.fx  # wea.py的X
                Y = (center_y - self.cy) * depth_m / self.fy
                Z = depth_m  # wea.py的Z（深度距离）

                # 保存目标的Z和X
                target_z = Z
                target_x = X

                # 发布3D坐标
                point_msg = PointStamped()
                point_msg.header = rgb_msg.header
                point_msg.header.frame_id = "berxel_camera_color_optical_frame"
                point_msg.point.x = X
                point_msg.point.y = Y
                point_msg.point.z = Z
                self.pub_center_3d.publish(point_msg)

                # 绘制3D坐标文本
                info_text = f"3D:({X:.2f},{Y:.2f},{Z:.2f})m"
                cv2.putText(annotated, info_text, (int(x1), int(y1)-25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 2)

        # ====================== 执行指令（适配修改）=====================
        if target_detected:
            # 检测到目标：发送 (Z, X, 0) 指令
            self.send_control_commands(z=target_z, x=target_x)
        
        # 发布可视化图像
        try:
            vis_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
            self.pub_vis.publish(vis_msg)
        except CvBridgeError as e:
            self.get_logger().error(f"可视化图像发布失败: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = BoxCenter3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点关闭")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

