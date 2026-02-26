import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('map_switch'), 
        'config', 
        'map_switch.yaml'
    )
    
    map_switch_node = Node(
        package='map_switch',
        executable='map_switch_node',
        name='map_switch_node',
        output='screen',
        parameters=[params]
    )
    
    return LaunchDescription([map_switch_node])
