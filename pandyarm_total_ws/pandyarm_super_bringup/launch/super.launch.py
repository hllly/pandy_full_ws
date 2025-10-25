# Author: hll <1757853547@qq.com>
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import OpaqueFunction
import os

def generate_launch_description():
    profile_arg = DeclareLaunchArgument('profile', default_value='sim')
    left_ns  = DeclareLaunchArgument('left_ns', default_value='/left')
    right_ns = DeclareLaunchArgument('right_ns', default_value='/right')

    # 提供各子系统的启用开关，便于灵活组合。
    include_world_labeling = DeclareLaunchArgument('include_world_labeling', default_value='true')
    include_world_distance_cpp = DeclareLaunchArgument('include_world_distance_cpp', default_value='true')
    include_world_aggregator = DeclareLaunchArgument('include_world_aggregator', default_value='true')
    include_planner_stats_bridge = DeclareLaunchArgument('include_planner_stats_bridge', default_value='true')
    include_safety_fusion = DeclareLaunchArgument('include_safety_fusion', default_value='true')
    include_safety_manager = DeclareLaunchArgument('include_safety_manager', default_value='true')
    include_safety_actions = DeclareLaunchArgument('include_safety_actions', default_value='true')

    def launch_fn(context, *args, **kwargs):
        L = LaunchConfiguration('left_ns').perform(context)
        R = LaunchConfiguration('right_ns').perform(context)
        do_world = LaunchConfiguration('include_world_labeling').perform(context) == 'true'
        do_cppdist = LaunchConfiguration('include_world_distance_cpp').perform(context) == 'true'
        do_agg = LaunchConfiguration('include_world_aggregator').perform(context) == 'true'
        do_bridge = LaunchConfiguration('include_planner_stats_bridge').perform(context) == 'true'
        do_fuse = LaunchConfiguration('include_safety_fusion').perform(context) == 'true'
        do_mgr = LaunchConfiguration('include_safety_manager').perform(context) == 'true'
        do_act = LaunchConfiguration('include_safety_actions').perform(context) == 'true'
        ld = []

        if do_world:
            # 为每条机械臂加载世界审计流程。
            for ns in (L, R):
                ld.append(GroupAction(actions=[
                    PushRosNamespace(ns),
                    IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory('pandyarm_moveit_world_audit'),'launch','world_audit.launch.py')))
                ]))

        if do_cppdist:
            # 为每条机械臂引入 C++ 距离节点以计算安全间隙。
            for side in ('left','right'):
                ns = L if side=='left' else R
                ld.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('pandyarm_world_distance_cpp'),'launch','world_distance.launch.py')),
                    launch_arguments={
                        'display_traj_topic': '/display_planned_path',
                        'publish_ns': ns,
                        'class_mapping_yaml': os.path.join(get_package_share_directory('pandyarm_world_semantics'),'config','class_mapping.yaml')
                    }.items()))

        if do_agg:
            # 汇总最近物体的数据并输出统一话题。
            ld.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('pandyarm_world_nearest_aggregator'),'launch','aggregator.launch.py'))))

        if do_bridge:
            for ns in (L, R):
                ld.append(GroupAction(actions=[
                    PushRosNamespace(ns),
                    IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory('pandyarm_planner_stats_bridge'),'launch','planner_stats.launch.py')))
                ]))

        if do_fuse:
            ld.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('pandyarm_safety_fusion'),'launch','fusion.launch.py'))))

        if do_mgr:
            ld.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('pandyarm_safety_manager'),'launch','safety_bringup.launch.py'))))

        if do_act:
            ld.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('pandyarm_safety_actions'),'launch','safety_actions.launch.py'))))

        return ld

    return LaunchDescription([
        profile_arg, left_ns, right_ns,
        include_world_labeling, include_world_distance_cpp, include_world_aggregator,
        include_planner_stats_bridge, include_safety_fusion, include_safety_manager,
        include_safety_actions, OpaqueFunction(function=launch_fn)
    ])
