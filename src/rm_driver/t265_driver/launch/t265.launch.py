"""
Intel RealSense T265 Launch File
从 config/t265.yaml 加载配置参数
通过 yaml 中的 camera_name 控制话题前缀
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('t265_driver')
    config_file = os.path.join(package_dir, 'config', 't265.yaml')
    
    # 读取 yaml 文件获取 camera_name
    with open(config_file, 'r') as f:
        config_params = yaml.safe_load(f)
        camera_name = config_params['/**']['ros__parameters'].get('camera_name', 'camera')
    
    return LaunchDescription([
        # T265 相机节点
        Node(
            package='t265_driver',
            executable='t265_camera_node',
            namespace=camera_name,
            name=camera_name,
            output='screen',
            parameters=[config_file],
        ),
    ])
