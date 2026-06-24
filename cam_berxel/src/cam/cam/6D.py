#!/usr/bin/env python3
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import open3d as o3d
import numpy as np
import time
import os
from geometry_msgs.msg import PoseStamped, TransformStamped
from visualization_msgs.msg import Marker
import tf2_ros
from tf_transformations import quaternion_from_matrix

# ---------- 离线模型 ----------
CACHE_DIR = '/home/ssr01/open3d/model/model_cache'
model = o3d.io.read_point_cloud(os.path.join(CACHE_DIR, 'target.pcd'))
model_fpfh_data = np.load(os.path.join(CACHE_DIR, 'target_fpfh.npz'))['data']
model_fpfh = o3d.pipelines.registration.Feature()
model_fpfh.data = model_fpfh_data.T.astype(np.float32)   # (33,n)

# 预计算模型信息
model_diameter = np.linalg.norm(model.get_max_bound() - model.get_min_bound())
model_center = model.get_center()


# ---------- ROS 2 节点 ----------
class O3dTrackerNode(Node):
    def __init__(self):
        super().__init__('o3d_tracker')
        self.sub = self.create_subscription(
            PointCloud2, '/berxel_cloudpoint', self.callback, 1)
        self.pose_pub = self.create_publisher(PoseStamped, '/tracked_pose', 10)
        self.marker_pub = self.create_publisher(Marker, '/tracked_object_marker', 10)  # 新增标记发布器
        self.br = tf2_ros.TransformBroadcaster(self)
        self.get_logger().info('Open3D tracker started, listening /berxel_cloudpoint')

    def publish_sphere_marker(self, position, frame_id, marker_id=0):
        """发布球体标记"""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = frame_id
        marker.ns = "tracked_objects"
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # 设置球体位置和尺寸
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.pose.orientation.w = 1.0  # 单位四元数
        
        # 球体尺寸（直径0.1米）
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.1
        
        # 颜色（红色，半透明）
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.8  # 透明度
        
        # 生存时间（持续显示）
        marker.lifetime = rclpy.duration.Duration(seconds=1.0).to_msg()
        
        self.marker_pub.publish(marker)

    def publish_arrow_marker(self, position, orientation, frame_id, marker_id=1):
        """可选：发布箭头标记显示方向"""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = frame_id
        marker.ns = "tracked_objects"
        marker.id = marker_id
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        
        # 设置箭头位置和方向
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.pose.orientation = orientation
        
        # 箭头尺寸
        marker.scale.x = 0.15  # 箭头长度
        marker.scale.y = 0.03  # 箭头宽度
        marker.scale.z = 0.03  # 箭头高度
        
        # 颜色（绿色）
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.8
        
        # 生存时间
        marker.lifetime = rclpy.duration.Duration(seconds=1.0).to_msg()
        
        self.marker_pub.publish(marker)

    def clear_old_markers(self, frame_id):
        """清除旧标记"""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = frame_id
        marker.ns = "tracked_objects"
        marker.action = Marker.DELETEALL
        self.marker_pub.publish(marker)

    # ---------- 主回调 ----------
    def callback(self, msg: PointCloud2):
        t0 = time.time()

        # 1. 基础数据提取
        cloud_arr = np.frombuffer(msg.data, dtype=np.dtype([
            ('x', np.float32), ('y', np.float32), ('z', np.float32), ('_', np.float32)]))
        xyz = np.column_stack((cloud_arr['x'], cloud_arr['y'], cloud_arr['z']))
        xyz = xyz[~np.isnan(xyz).any(axis=1)]
        
        # 2. ROI区域滤波
        distances = np.linalg.norm(xyz, axis=1)
        roi_mask = (distances > 0.3) & (distances < 0.8)
        xyz = xyz[roi_mask]
        
        if xyz.shape[0] < 100:
            return

        # 3. 构造Open3D点云
        scene = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
        
        # 4. 体素下采样
        voxel = 0.008
        scene = scene.voxel_down_sample(voxel)
        
        if len(scene.points) < 50:
            return
            
        # 5. DBSCAN聚类
        labels = np.array(scene.cluster_dbscan(
            eps=0.025,
            min_points=30,
            print_progress=False
        ))
        
        unique_labels, counts = np.unique(labels, return_counts=True)
        valid_clusters = [label for label in unique_labels if label != -1]
        self.get_logger().info(f'Found {len(valid_clusters)} clusters')
        
        if not valid_clusters:
            return

        match_found = False
        for i in valid_clusters:
            idx = np.where(labels == i)[0]
            cand = scene.select_by_index(idx)
            
            if len(cand.points) < 50:
                continue

            self.get_logger().info(f'Processing cluster {i} with {len(cand.points)} points')

            try:
                # 6. FPFH特征计算
                cand_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
                    cand, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel*4, max_nn=100))

                # 7. RANSAC粗配准
                ransac_dist = 0.03
                
                result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
                    source=model,
                    target=cand,
                    source_feature=model_fpfh,
                    target_feature=cand_fpfh,
                    mutual_filter=True,
                    max_correspondence_distance=ransac_dist,
                    estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
                    ransac_n=4,
                    checkers=[
                        o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.8),
                        o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(ransac_dist)
                    ],
                    criteria=o3d.pipelines.registration.RANSACConvergenceCriteria(500000, 0.99)
                )

                if len(result.correspondence_set) < 10:
                    self.get_logger().warn(f'Cluster {i}: Too few correspondences ({len(result.correspondence_set)})')
                    continue

                # 8. ICP精修
                icp_dist = 0.01
                icp = o3d.pipelines.registration.registration_icp(
                    source=model,
                    target=cand,
                    max_correspondence_distance=icp_dist,
                    init=result.transformation,
                    estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane()
                )

                # 9. 发布结果和标记
                if icp.fitness > 0.15:
                    T = icp.transformation
                    t_vec = T[:3, 3]
                    
                    distance = np.linalg.norm(t_vec)
                    if not (0.3 < distance < 0.9):
                        self.get_logger().warn(f'Cluster {i}: Implausible position {distance:.3f}m')
                        continue
                        
                    if np.any(np.isnan(T)) or np.any(np.isinf(T)):
                        self.get_logger().warn(f'Cluster {i}: Invalid transformation matrix')
                        continue
                        
                    q_xyzw = quaternion_from_matrix(T)

                    # 发布姿态
                    pose_msg = PoseStamped()
                    pose_msg.header.stamp = self.get_clock().now().to_msg()
                    pose_msg.header.frame_id = msg.header.frame_id
                    pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z = t_vec
                    pose_msg.pose.orientation.x, pose_msg.pose.orientation.y, pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = q_xyzw
                    self.pose_pub.publish(pose_msg)

                    # 发布TF变换
                    tf = TransformStamped()
                    tf.header.stamp = pose_msg.header.stamp
                    tf.header.frame_id = msg.header.frame_id
                    tf.child_frame_id = 'tracked_object'
                    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = t_vec
                    tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q_xyzw
                    self.br.sendTransform(tf)

                    # 发布球体标记（主要标记）
                    self.publish_sphere_marker(t_vec, msg.header.frame_id, marker_id=0)
                    
                    # # 可选：发布箭头标记显示方向
                    # from geometry_msgs.msg import Quaternion
                    # arrow_orientation = Quaternion()
                    # arrow_orientation.x, arrow_orientation.y, arrow_orientation.z, arrow_orientation.w = q_xyzw
                    # self.publish_arrow_marker(t_vec, arrow_orientation, msg.header.frame_id, marker_id=1)

                    # self.get_logger().info(
                    #     f'Match! cluster={i}, fitness={icp.fitness:.3f}, inliers={len(result.correspondence_set)}  '
                    #     f't=({t_vec[0]*1000:.1f}, {t_vec[1]*1000:.1f}, {t_vec[2]*1000:.1f}) mm')
                    # match_found = True
                    # break

            except Exception as e:
                self.get_logger().warn(f'Error in cluster {i}: {str(e)}')
                continue

        if not match_found:
            # 如果没有匹配，清除旧标记
            self.clear_old_markers(msg.header.frame_id)
            self.get_logger().warn('No good match found in any cluster')
            
        fps = 1/(time.time()-t0)
        self.get_logger().info(f'FPS: {fps:.1f}')


# ---------- main ----------
def main(args=None):
    rclpy.init(args=args)
    node = O3dTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()