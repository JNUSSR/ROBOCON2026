import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 相机配置路径
    param_dir = os.path.join(
        get_package_share_directory('berxel_camera_ros2'), 
        'config', 'berxel_ihawk_100.yaml'
    )
    
    
    return LaunchDescription([
        # 1. 启动深度相机（已对齐）
        Node(
            package='berxel_camera_ros2',
            executable='berxel_camera_ros2',
            name='berxel_camera',
            parameters=[param_dir],
            output='screen',
            remappings=[
                # 确保话题名称一致
                ('/color/image_raw', '/color/color_raw'),
                ('/depth/image_raw', '/depth/depth_raw'),
            ]
        ),
        
        # 2. 启动YOLO 3D检测节点
        Node(
            package='cam',  # 替换为你的包名
            executable='wea_zong1',      # 可执行文件名（对应setup.py的console_scripts里的wea1）
            name='wea_zong1_node',       # 节点名称（自定义，避免冲突即
            #executable='box_center_3d',
            #name='box_detector',
            output='screen',
            parameters=[{
                'conf_threshold': 0.5,
            }],
            remappings=[
                ('/color/color_raw', '/color/color_raw'),
                ('/depth/depth_raw', '/depth/depth_raw'),
            ]
        ),
        
        # 3. （可选）静态TF发布 - 如果相机TF未自动发布
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 
                      'base_link', 'berxel_camera_color_optical_frame']
        ),
        
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        ),
        
    ])
