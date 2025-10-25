# Author: hll <1757853547@qq.com>
from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        Node(package='pandyarm_planner_stats_bridge', executable='bridge.py', output='screen')
    ])
