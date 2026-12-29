from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def filter_nodes(context):
    selection = LaunchConfiguration('filter').perform(context)
    names = ['kf', 'ekf', 'pf'] if selection == 'all' else [selection]
    executables = [name + '_node' for name in names] + ['ground_truth_checker']
    return [Node(package='filters', executable=name, name=name, output='screen')
            for name in executables]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('filter', default_value='all',
                              choices=['all', 'kf', 'ekf', 'pf']),
        OpaqueFunction(function=filter_nodes),
    ])
