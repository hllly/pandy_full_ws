# Author: hll <1757853547@qq.com>
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('pandyarm_safety_actions'),'config','actions.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=cfg),
        Node(package='pandyarm_safety_actions', executable='safety_controller_bridge.py', output='screen',
             parameters=[LaunchConfiguration('config')]),
        Node(package='pandyarm_safety_actions', executable='retreat_executor.py', output='screen',
             parameters=[LaunchConfiguration('config')]),
        Node(package='pandyarm_safety_actions', executable='canopen_sdo_safety.py', output='screen',
             parameters=[LaunchConfiguration('config')])
    ])
