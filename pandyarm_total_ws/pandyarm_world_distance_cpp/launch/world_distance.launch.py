# Author: hll <1757853547@qq.com>
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('display_traj_topic', default_value='/display_planned_path'),
        DeclareLaunchArgument('publish_ns', default_value=''),
        DeclareLaunchArgument('class_mapping_yaml', default_value=''),
        Node(package='pandyarm_world_distance_cpp', executable='world_distance_node', output='screen',
             parameters=[{
               'display_traj_topic': LaunchConfiguration('display_traj_topic'),
               'publish_ns': LaunchConfiguration('publish_ns'),
               'class_mapping_yaml': LaunchConfiguration('class_mapping_yaml')
             }])
    ])
