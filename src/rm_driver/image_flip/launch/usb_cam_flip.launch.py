"""
USB Camera Flip Launch File
合并 USB Camera 和图像翻转功能的单一节点启动文件
从 config/usb_cam_flip.yaml 加载配置参数
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('image_flip')
    config_file = os.path.join(package_dir, 'config', 'usb_cam_flip.yaml')
    
    return LaunchDescription([
        # USB Camera Flip 节点
        Node(
            package='image_flip',
            executable='usb_cam_flip_node',
            name='usb_cam_flip_node',
            output='screen',
            parameters=[config_file],
        ),
    ])
