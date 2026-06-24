# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import PointCloud2
# import open3d as o3d
# import numpy as np
# from sensor_msgs_py import point_cloud2
# from datetime import datetime
# import os

# class RawCloudSaver(Node):
#     def __init__(self):
#         super().__init__('raw_cloud_saver')
#         self.subscription = self.create_subscription(
#             PointCloud2, '/berxel_cloudpoint', self.callback, 10)
#         self.saved_cnt = 0
#         self.output_dir = "/home/ssr01/cam_berxel/ply"
#         os.makedirs(self.output_dir, exist_ok=True)
#         self.get_logger().info('等待原始点云... 按 Ctrl-C 停止')

#     def callback(self, msg: PointCloud2):
#         # 只读 xyz
#         points = list(point_cloud2.read_points(
#             msg, field_names=("x", "y", "z"), skip_nans=True))
#         if not points:
#             self.get_logger().warn('空点云，跳过')
#             return

#         # pcd = o3d.geometry.PointCloud()
#         # pcd.points = o3d.utility.Vector3dVector(np.array(points))
#         xyz = np.array([[p[0], p[1], p[2]] for p in points], dtype=np.float64)
#         pcd = o3d.geometry.PointCloud()
#         pcd.points = o3d.utility.Vector3dVector(xyz)

#         # 文件名
#         ts = datetime.now().strftime('%H%M%S_%f')[:-3]
#         basename = f"raw_cloud_{ts}_{self.saved_cnt:04d}"
#         ply_path = os.path.join(self.output_dir, basename + ".ply")
#         o3d.io.write_point_cloud(ply_path, pcd, write_ascii=False)
#         self.get_logger().info(f'已保存帧 {self.saved_cnt:04d} → {basename}.ply')
#         self.saved_cnt += 1

# def main(args=None):
#     rclpy.init(args=args)
#     node = RawCloudSaver()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         node.get_logger().info(f'共保存 {node.saved_cnt} 帧，退出')
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import open3d as o3d
import numpy as np
from sensor_msgs_py import point_cloud2
from datetime import datetime
import os

class RawCloudSaver(Node):
    def __init__(self):
        super().__init__('raw_cloud_saver')
        self.subscription = self.create_subscription(
            PointCloud2, '/berxel_cloudpoint', self.callback, 10)
        self.saved_cnt = 0
        self.output_dir = "/home/ssr01/cam_berxel/ply"
        os.makedirs(self.output_dir, exist_ok=True)
        self.get_logger().info('等待原始点云... 按 Ctrl-C 停止')

    def callback(self, msg: PointCloud2):
        # 只读 xyz
        points = list(point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True))
        if not points:
            self.get_logger().warn('空点云，跳过')
            return

        xyz = np.array([[p[0], p[1], p[2]] for p in points], dtype=np.float64)
        
        # 过滤1米范围内的点
        filtered_xyz = self.filter_points_in_1m_range(xyz)
        
        if len(filtered_xyz) == 0:
            self.get_logger().warn('1米范围内无点云数据，跳过')
            return

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(filtered_xyz)

        # 文件名
        ts = datetime.now().strftime('%H%M%S_%f')[:-3]
        basename = f"raw_cloud_1m_{ts}_{self.saved_cnt:04d}"
        ply_path = os.path.join(self.output_dir, basename + ".ply")
        o3d.io.write_point_cloud(ply_path, pcd, write_ascii=False)
        
        original_count = len(xyz)
        filtered_count = len(filtered_xyz)
        self.get_logger().info(f'已保存帧 {self.saved_cnt:04d} → {basename}.ply '
                              f'({filtered_count}/{original_count} 点, {filtered_count/original_count*100:.1f}%)')
        self.saved_cnt += 1

    def filter_points_in_1m_range(self, points):
        """
        过滤距离原点1米范围内的点云
        """
        # 计算每个点到原点的距离
        distances = np.linalg.norm(points, axis=1)
        
        # 选择距离在1米以内的点
        mask = distances <= 2.0
        filtered_points = points[mask]
        
        # 记录统计信息
        if len(points) > 0:
            self.get_logger().debug(f'距离统计: 最小={distances.min():.3f}m, 最大={distances.max():.3f}m, '
                                  f'1米内点数={len(filtered_points)}/{len(points)}')
        
        return filtered_points

def main(args=None):
    rclpy.init(args=args)
    node = RawCloudSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(f'共保存 {node.saved_cnt} 帧1米范围内点云，退出')
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()