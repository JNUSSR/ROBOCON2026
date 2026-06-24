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
model_fpfh.data = model_fpfh_data.T.astype(np.float32)

# 预下采样模型以提高性能
model = model.voxel_down_sample(0.005)


# ---------- ROS 2 节点 ----------
class O3dTrackerNode(Node):
    def __init__(self):
        super().__init__('o3d_tracker')
        self.sub = self.create_subscription(
            PointCloud2, '/berxel_cloudpoint', self.callback, 1)
        self.pose_pub = self.create_publisher(PoseStamped, '/tracked_pose', 10)
        self.marker_pub = self.create_publisher(Marker, '/tracked_object_marker', 10)
        self.br = tf2_ros.TransformBroadcaster(self)
        
        # 添加状态变量
        self.last_pose = None
        self.consecutive_failures = 0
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
        
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.pose.orientation.w = 1.0
        
        marker.scale.x = 0.08  # 稍微小一点的球体
        marker.scale.y = 0.08
        marker.scale.z = 0.08
        
        marker.color.r = 0.0   # 改为绿色，更显眼
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.9   # 更不透明
        
        marker.lifetime = rclpy.duration.Duration(seconds=2.0).to_msg()  # 延长显示时间
        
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
        
        # 2. ROI区域滤波 - 根据检测到的位置调整
        distances = np.linalg.norm(xyz, axis=1)
        if self.last_pose is not None:
            # 如果之前有检测，缩小搜索范围
            last_pos = np.array([self.last_pose.pose.position.x, 
                               self.last_pose.pose.position.y, 
                               self.last_pose.pose.position.z])
            pos_distances = np.linalg.norm(xyz - last_pos, axis=1)
            roi_mask = pos_distances < 0.2  # 只搜索上次位置周围20cm
        else:
            # 首次检测，使用大范围
            roi_mask = (distances > 0.4) & (distances < 0.8)
        
        xyz = xyz[roi_mask]
        
        if xyz.shape[0] < 50:  # 降低点数要求
            self.consecutive_failures += 1
            if self.consecutive_failures > 10:  # 连续10次失败则重置
                self.last_pose = None
            return

        # 3. 构造Open3D点云
        scene = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
        
        # 4. 体素下采样 - 使用稍大的体素
        voxel = 0.01  # 从0.008增加到0.01
        scene = scene.voxel_down_sample(voxel)
        
        if len(scene.points) < 30:  # 降低点数要求
            return
            
        # 5. 为整个场景估计法线
        scene.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(radius=voxel*2, max_nn=20))  # 减少参数
            
        # 6. DBSCAN聚类 - 使用更宽松的参数
        labels = np.array(scene.cluster_dbscan(
            eps=0.03,  # 增加搜索半径
            min_points=20,  # 降低最小点数
            print_progress=False
        ))
        
        unique_labels, counts = np.unique(labels, return_counts=True)
        valid_clusters = [(label, count) for label, count in zip(unique_labels, counts) 
                         if label != -1 and count > 40]  # 过滤太小簇
        
        if not valid_clusters:
            return

        # 按簇大小排序，优先处理大簇
        valid_clusters.sort(key=lambda x: x[1], reverse=True)
        
        match_found = False
        for i, count in valid_clusters[:2]:  # 只处理前2个最大的簇
            idx = np.where(labels == i)[0]
            
            # 创建候选点云
            cand_points = np.asarray(scene.points)[idx]
            cand_normals = np.asarray(scene.normals)[idx]
            
            cand = o3d.geometry.PointCloud()
            cand.points = o3d.utility.Vector3dVector(cand_points)
            cand.normals = o3d.utility.Vector3dVector(cand_normals)
            
            if len(cand.points) < 40:
                continue

            try:
                # 7. FPFH特征计算 - 减少参数
                cand_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
                    cand, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel*3, max_nn=50))  # 减少邻域点

                # 8. 快速RANSAC配准
                ransac_dist = 0.04  # 增加距离阈值
                
                result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
                    source=model,
                    target=cand,
                    source_feature=model_fpfh,
                    target_feature=cand_fpfh,
                    mutual_filter=False,  # 关闭相互过滤提高速度
                    max_correspondence_distance=ransac_dist,
                    estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
                    ransac_n=3,  # 减少采样点数
                    checkers=[
                        o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(ransac_dist)
                    ],
                    criteria=o3d.pipelines.registration.RANSACConvergenceCriteria(100000, 0.99)  # 大幅减少迭代
                )

                if len(result.correspondence_set) < 15:  # 稍微提高要求
                    continue

                # 9. 快速ICP精修
                icp_dist = 0.015
                icp = o3d.pipelines.registration.registration_icp(
                    source=model,
                    target=cand,
                    max_correspondence_distance=icp_dist,
                    init=result.transformation,
                    estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(),  # 使用更快的PointToPoint
                    criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=30)  # 限制迭代次数
                )

                # 10. 发布结果
                if icp.fitness > 0.2:  # 稍微提高阈值
                    T = icp.transformation
                    t_vec = T[:3, 3]
                    
                    # 位置平滑
                    if self.last_pose is not None:
                        last_pos = np.array([self.last_pose.pose.position.x, 
                                           self.last_pose.pose.position.y, 
                                           self.last_pose.pose.position.z])
                        current_pos = np.array(t_vec)
                        if np.linalg.norm(current_pos - last_pos) > 0.1:  # 位置突变检查
                            continue
                    
                    q_xyzw = quaternion_from_matrix(T)

                    # 发布姿态
                    pose_msg = PoseStamped()
                    pose_msg.header.stamp = self.get_clock().now().to_msg()
                    pose_msg.header.frame_id = msg.header.frame_id
                    pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z = t_vec
                    pose_msg.pose.orientation.x, pose_msg.pose.orientation.y, pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = q_xyzw
                    self.pose_pub.publish(pose_msg)
                    self.last_pose = pose_msg

                    # 发布TF变换
                    tf = TransformStamped()
                    tf.header.stamp = pose_msg.header.stamp
                    tf.header.frame_id = msg.header.frame_id
                    tf.child_frame_id = 'tracked_object'
                    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = t_vec
                    tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q_xyzw
                    self.br.sendTransform(tf)

                    # 发布球体标记
                    self.publish_sphere_marker(t_vec, msg.header.frame_id)

                    self.get_logger().info(
                        f'Match! cluster={i}, fitness={icp.fitness:.3f}  '
                        f't=({t_vec[0]*1000:.1f}, {t_vec[1]*1000:.1f}, {t_vec[2]*1000:.1f}) mm')
                    
                    self.consecutive_failures = 0
                    match_found = True
                    break

            except Exception as e:
                continue

        if not match_found:
            self.consecutive_failures += 1
            if self.consecutive_failures > 10:
                self.last_pose = None
                self.clear_old_markers(msg.header.frame_id)
            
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