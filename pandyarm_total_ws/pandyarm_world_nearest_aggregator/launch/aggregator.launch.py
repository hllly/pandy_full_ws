# Author: hll <1757853547@qq.com>
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('pandyarm_world_nearest_aggregator'),'config','aggregator.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=cfg),
        Node(package='pandyarm_world_nearest_aggregator', executable='world_nearest_aggregator.py', output='screen',
             parameters=[LaunchConfiguration('config')])
    ])
