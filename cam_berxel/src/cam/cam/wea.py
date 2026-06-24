import rclpy
import time
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Int32, Float32MultiArray
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
import cv2
import numpy as np
from ultralytics import YOLO
import message_filters  # 用于时间同步
import serial  # 新增串口依赖


class BoxCenter3DNode(Node):
    def __init__(self):
        super().__init__('box_center_3d')
        self.bridge = CvBridge()
        
        # ========== MAVLink 配置（参考shang.py） ==========
        self.USE_SERIAL = True  # 串口使用开关
        self.SERIAL_PORT = '/dev/ttyCH341USB0'  # 串口设备（根据实际修改）
        self.BAUDRATE = 115200
        self.MAV_SYS_ID = 1
        self.MAV_COMP_ID = 1
        self.SEND_INTERVAL = 0.1  # MAVLink发送频率（秒）
        self.last_send_time = 0.0  # 上次发送时间
        
        # 初始化MAVLink
        self.ser, self.mav = self.initialize_mavlink(
            self.SERIAL_PORT, self.BAUDRATE, self.MAV_SYS_ID, self.MAV_COMP_ID
        )
        
        # ========== 参数配置 ==========
        self.declare_parameter('conf_threshold', 0.5)
        self.declare_parameter('box_aspect_ratio', 1.5)  # 长宽比假设
        self.declare_parameter('box_depth_ratio', 0.3)   # 深度占宽度的比例
        self.conf_threshold = self.get_parameter('conf_threshold').value
        
        # 相机内参（将从CameraInfo获取）
        self.fx = self.fy = self.cx = self.cy = None
        self.camera_info_received = False
        
        # ========== 加载YOLO模型 ==========
        self.get_logger().info("Loading YOLO model...")
        # 根据你的模型类型选择task
        self.model = YOLO("/home/ssr01/yolo/ultralytics-main/model/weapon.engine", 
                         task='detect')  # 或 'obb' 如果你用旋转框
        self.get_logger().info("YOLO model loaded.")
        
        # ========== 发布器 ==========
        self.pub_vis = self.create_publisher(Image, '/camera/result/image_raw', 10)
        self.pub_center_3d = self.create_publisher(PointStamped, '/box/center_3d', 10)
        self.pub_center_pixels = self.create_publisher(Float32MultiArray, '/box/center_pixels', 10)
        
        # ========== 订阅器（时间同步）==========
        # 方法1：使用message_filters进行硬同步（推荐）
        self.sub_rgb = message_filters.Subscriber(
            self, Image, '/color/color_raw', 
            qos_profile=qos_profile_sensor_data)
        self.sub_depth = message_filters.Subscriber(
            self, Image, '/depth/depth_raw',
            qos_profile=qos_profile_sensor_data)
        
        # 时间同步策略：近似同步，允许50ms误差
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.sub_rgb, self.sub_depth], queue_size=10, slop=0.05)
        self.sync.registerCallback(self.synced_callback)
        
        # 相机内参订阅
        self.sub_camera_info = self.create_subscription(
            CameraInfo, '/color/camera_info', 
            self.camera_info_callback, 10)
        
        self.get_logger().info('3D Box Center Node initialized. Waiting for camera info...')

    def initialize_mavlink(self, port, baudrate, sys_id, comp_id):
        """初始化MAVLink连接（参考shang.py）"""
        if not self.USE_SERIAL:
            self.get_logger().info("[MAVLink] 串口功能已禁用，跳过初始化")
            return None, None
        
        try:
            ser = serial.Serial(port, baudrate, timeout=1)
            mav = MAVLink(ser, srcSystem=sys_id, srcComponent=comp_id)
            self.get_logger().info(f"[MAVLink] 已连接到 {port} @ {baudrate}bps")
            self.get_logger().info(f"[MAVLink] 系统ID: {sys_id}, 组件ID: {comp_id}")
            return ser, mav
        except Exception as e:
            self.get_logger().error(f"[MAVLink] 初始化失败: {e}")
            return None, None

    def send_mavlink_position(self, x, y, z):
        """
        通过MAVLink发送3D坐标（相机坐标系）
        x: 左右方向（右为正）
        y: 上下方向（下为正）
        z: 前后方向（远为正）
        """
        if not self.USE_SERIAL:
            self.get_logger().info(f"[MAVLink] 串口禁用 - 待发送坐标: X={x*100:.2f}cm, Y={y*100:.2f}cm, Z={z*100:.2f}cm")
            return True
        
        # 检查MAVLink初始化状态
        if self.mav is None:
            self.get_logger().warn("[MAVLink] MAVLink未初始化，跳过发送")
            return False
        
        try:
            # 使用apriltag_send发送坐标（与shang.py保持一致）
            self.mav.apriltag_send(float(x), float(y), float(z))
            return True
        except Exception as e:
            self.get_logger().error(f"[MAVLink] 发送失败: {e}")
            return False

    def camera_info_callback(self, msg: CameraInfo):
        """获取相机内参"""
        if not self.camera_info_received:
            self.fx = msg.k[0]  # 焦距x
            self.fy = msg.k[4]  # 焦距y
            self.cx = msg.k[2]  # 主点x
            self.cy = msg.k[5]  # 主点y
            self.camera_info_received = True
            self.get_logger().info(f'Camera info received: fx={self.fx:.2f}, fy={self.fy:.2f}, '
                                 f'cx={self.cx:.2f}, cy={self.cy:.2f}')

    def synced_callback(self, rgb_msg: Image, depth_msg: Image):
        """同步回调：RGB和深度图已对齐"""
        try:
            cv_img = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            # 16UC1: 毫米为单位
            depth_img = self.bridge.imgmsg_to_cv2(depth_msg, '16UC1')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        h, w = cv_img.shape[:2]
        
        # 等待相机内参
        if not self.camera_info_received:
            self.get_logger().warn_throttle(5.0, 'Waiting for camera info...')
            return

        # ========== YOLO推理 ==========
        results = self.model(cv_img, imgsz=640, conf=self.conf_threshold)
        annotated = results[0].plot()
        
        # ========== 处理检测结果 ==========
        boxes = results[0].boxes  # 标准检测框
        # 如果使用OBB: boxes = results[0].obb
        
        if boxes is not None and len(boxes) > 0:
            for idx, box in enumerate(boxes):
                # 提取检测框信息 [x1, y1, x2, y2, conf, cls]
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                conf = float(box.conf[0])
                cls_id = int(box.cls[0])
                
                # 只处理目标类别（根据你的数据集调整）
                if cls_id != 0:
                    continue
                
                # 计算2D框参数
                box_w = x2 - x1
                box_h = y2 - y1
                center_x = (x1 + x2) / 2
                center_y = (y1 + y2) / 2
                
                # ========== 深度采样策略 ==========
                # 方法1：中心点深度（易受噪声影响）
                # depth_mm = self.get_depth_at_point(depth_img, int(center_x), int(center_y))
                
                # 方法2：框内中值深度（更鲁棒）
                depth_mm = self.get_median_depth_in_box(depth_img, int(x1), int(y1), int(x2), int(y2))
                
                if depth_mm <= 0 or depth_mm > 10000:  # 有效范围0-10米
                    self.get_logger().warn(f'Invalid depth: {depth_mm}mm at box {idx}')
                    continue
                
                depth_m = depth_mm / 1000.0  # 转换为米
                
                # ========== 计算3D体心坐标 ==========
                # 数学推导：
                # 相机坐标系: Z轴向前，X向右，Y向下
                # 像素坐标 (u,v) -> 相机坐标 (X,Y,Z):
                # X = (u - cx) * Z / fx
                # Y = (v - cy) * Z / fy
                # Z = depth
                
                X = (center_x - self.cx) * depth_m / self.fx
                Y = (center_y - self.cy) * depth_m / self.fy
                Z = depth_m
                
                # 估计长方体尺寸（基于2D框和深度）
                # 假设：实际物体宽度 W，在深度Z处的像素宽度 w
                # w = W * fx / Z  =>  W = w * Z / fx
                real_width = box_w * depth_m / self.fx
                real_height = box_h * depth_m / self.fy
                # 假设深度方向尺寸与宽度成比例（根据实际包裹调整）
                real_depth = real_width * 0.6  # 假设包裹深度是宽度的60%
                
                # 体心 = 几何中心（假设相机看到正面）
                # 如果物体有厚度，体心在Z方向需要调整
                center_z_adjusted = Z + real_depth / 2  # 体心比表面深半个厚度
                
                X_center = (center_x - self.cx) * center_z_adjusted / self.fx
                Y_center = (center_y - self.cy) * center_z_adjusted / self.fy
                Z_center = center_z_adjusted
                
                # ========== 发布结果 ==========
                # 3D体心坐标（相机坐标系）
                point_msg = PointStamped()
                point_msg.header = rgb_msg.header
                point_msg.header.frame_id = "berxel_camera_color_optical_frame"  # 根据你的TF调整
                point_msg.point.x = X_center
                point_msg.point.y = Y_center
                point_msg.point.z = Z_center
                self.pub_center_3d.publish(point_msg)
                
                # 像素坐标
                pixel_msg = Float32MultiArray()
                pixel_msg.data = [float(center_x), float(center_y), float(depth_mm)]
                self.pub_center_pixels.publish(pixel_msg)
                
                # ========== MAVLink发送（按频率控制） ==========
                current_time = time.time()
                if current_time - self.last_send_time >= self.SEND_INTERVAL:
                    success = self.send_mavlink_position(X_center, Y_center, Z_center)
                    if success and self.USE_SERIAL:
                        self.get_logger().info(
                            f"[MAVLink TX] Box {idx}: "
                            f"X={X_center:.2f}m, Z={Z_center:.2f}m"
                        )
                    self.last_send_time = current_time
                
                # ========== 可视化 ==========
                # 绘制3D信息
                info_text = f"3D:({X_center:.2f},{Y_center:.2f},{Z_center:.2f})m"
                size_text = f"Size:{real_width:.2f}x{real_height:.2f}x{real_depth:.2f}m"
                
                cv2.putText(annotated, info_text, (int(x1), int(y1) - 25),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                cv2.putText(annotated, size_text, (int(x1), int(y1) - 5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
                
                # 绘制体心投影
                center_u = int(center_x)
                center_v = int(center_y)
                cv2.circle(annotated, (center_u, center_v), 5, (0, 0, 255), -1)
                cv2.line(annotated, (center_u-10, center_v), (center_u+10, center_v), (0, 255, 0), 2)
                cv2.line(annotated, (center_u, center_v-10), (center_u, center_v+10), (0, 255, 0), 2)
                
                self.get_logger().info(f'Box {idx}: Center=({X_center:.3f}, {Y_center:.3f}, {Z_center:.3f})m, '
                                     f'Size={real_width:.3f}x{real_height:.3f}x{real_depth:.3f}m')
        
        # 发布可视化图像
        vis_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        vis_msg.header = rgb_msg.header
        self.pub_vis.publish(vis_msg)

    def get_depth_at_point(self, depth_img, u, v):
        """获取单点深度"""
        h, w = depth_img.shape
        if 0 <= u < w and 0 <= v < h:
            return int(depth_img[v, u])
        return 0
    
    def get_median_depth_in_box(self, depth_img, x1, y1, x2, y2, sample_step=2):
        """
        获取检测框内的中值深度（鲁棒性更好）
        采样步长sample_step用于加速计算
        """
        h, w = depth_img.shape
        
        # 裁剪到有效范围
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w-1, x2), min(h-1, y2)
        
        # 提取ROI
        roi = depth_img[y1:y2, x1:x2]
        
        # 采样（降低计算量）
        roi_sampled = roi[::sample_step, ::sample_step]
        
        # 过滤无效值（0或异常大值）
        valid_depths = roi_sampled[(roi_sampled > 0) & (roi_sampled < 10000)]
        
        if len(valid_depths) == 0:
            return 0
        
        # 使用中值抵抗噪声
        return int(np.median(valid_depths))

def main(args=None):
    rclpy.init(args=args)
    node = BoxCenter3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 关闭串口（如果启用）
        if node.USE_SERIAL and node.ser is not None:
            node.ser.close()
            node.get_logger().info("[MAVLink] 串口已关闭")
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

