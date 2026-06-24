import rclpy, time
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
import cv2
import numpy as np
from ultralytics import YOLO , settings
import os




# ---------- 节点 ----------
class RgbCenterNode(Node):
    def __init__(self):
        super().__init__('center2')
        self.bridge = CvBridge()

        time.sleep(3)

        # 参数
        self.declare_parameter('cross_size', 15)
        self.cross_size = self.get_parameter('cross_size').value

        # YOLO-OBB TensorRT 引擎
        self.get_logger().info("Loading YOLOv8-OBB TensorRT engine...")
        self.model = YOLO("/home/ssr01/yolo/ultralytics-main/model/3.engine",task='detect',)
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

        self.get_logger().info('RGB center + YOLO-OBB node started.')

    # ---------- 回调 ----------
    def depth_callback(self, msg: Image):
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, '16UC1')
    def rgb_callback(self, msg: Image):
        if self.latest_depth is None:
            return  # 还没收到深度图
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        h, w = cv_img.shape[:2]
        # cx, cy = w // 2, h // 2

        # 1. YOLO-OBB 推理
        results = self.model(cv_img, imgsz=640, conf=0.5)
        annotated = results[0].plot()  # 带旋转框 + 标签

        # # 2. 获取所有旋转框信息
        # has_valid = False     
        # obb = results[0].obb  # 可能为 None
        # if obb is not None:
        #     # 中心点坐标（xy 格式，形状 [N, 2]）
        #     centers = obb.xywhr[..., :2].cpu().numpy().astype(int)
        #     confs   = obb.conf.cpu().numpy()
        #     cls_ids = obb.cls.cpu().numpy().astype(int)
        #     for (cx, cy), conf, cid in zip(centers, confs, cls_ids):
        #         if conf >= 0.5 and cid == 0:  # 按需改阈值/类别

        #             has_valid = True
        #             dist = 0    # 后续可换成真实深度
        #             text = f"{dist} mm"
        #             cv2.putText(annotated, text, (cx, cy),
        #                     cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        
        # # 3. 虚拟距离（后续可替换为深度图中心像素）
        # if has_valid:
        #     dist_msg = Int32()
        #     dist_msg.data = 0
        #     self.pub_dist.publish(dist_msg)

         # 2. 遍历每个框 → 取中心深度
        obb = results[0].obb
        if obb is not None:
            centers = obb.xywhr[..., :2].cpu().numpy().astype(int)
            confs   = obb.conf.cpu().numpy()
            cls_ids = obb.cls.cpu().numpy().astype(int)

            for (cx, cy), conf, cid in zip(centers, confs, cls_ids):
                if conf < 0.5 or cid != 0:
                    continue
                # 边界检查
                cx = np.clip(cx, 0, w - 1)
                cy = np.clip(cy, 0, h - 1)
                depth_mm = int(self.latest_depth[cy, cx])
                # 只发有效深度（>0）
                if depth_mm > 0:
                    text = f"{depth_mm} mm"
                    cv2.putText(annotated, text, (cx, cy),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                    dist_msg = Int32()
                    dist_msg.data = depth_mm
                    self.pub_dist.publish(dist_msg)

        # 4. 发布可视化图
        vis_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        vis_msg.header = msg.header
        self.pub_vis.publish(vis_msg)


# ------------------- main -------------------
def main(args=None):
    rclpy.init(args=args)
    node = RgbCenterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()