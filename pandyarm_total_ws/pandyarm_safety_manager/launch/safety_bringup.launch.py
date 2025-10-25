# Author: hll <1757853547@qq.com>
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('pandyarm_safety_manager'),'config','safety.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=cfg),
        Node(package='pandyarm_safety_manager', executable='safety_server.py', output='screen'),
        Node(package='pandyarm_safety_manager', executable='safety_autotrigger.py', output='screen',
             parameters=[LaunchConfiguration('config')])
    ])
