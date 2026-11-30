from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map_pcd',
            default_value='/home/yokota-dev-pc/dev/hakuou_robotics_work/map_optimized.pcd',
        ),
        DeclareLaunchArgument('lidar_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_z', default_value='0.0'),
        DeclareLaunchArgument('initial_roll', default_value='0.0'),
        DeclareLaunchArgument('initial_pitch', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('map_leaf_size', default_value='1.0'),
        DeclareLaunchArgument('map_crop_size', default_value='200.0'),
        DeclareLaunchArgument('scan_leaf_size', default_value='2.0'),
        DeclareLaunchArgument('ndt_resolution', default_value='2.0'),
        DeclareLaunchArgument('transformation_epsilon', default_value='0.01'),
        DeclareLaunchArgument('step_size', default_value='1.0'),
        DeclareLaunchArgument('max_path_poses', default_value='5000'),
        DeclareLaunchArgument('max_iterations', default_value='10'),
        DeclareLaunchArgument('ndt_num_threads', default_value='8'),
        DeclareLaunchArgument('ndt_search_method', default_value='DIRECT7'),
        Node(
            package='ndt_matching',
            executable='ndt_matching_node',
            name='ndt_matching',
            output='screen',
            parameters=[{
                'map_pcd': LaunchConfiguration('map_pcd'),
                'lidar_topic': LaunchConfiguration('lidar_topic'),
                'initial_x': LaunchConfiguration('initial_x'),
                'initial_y': LaunchConfiguration('initial_y'),
                'initial_z': LaunchConfiguration('initial_z'),
                'initial_roll': LaunchConfiguration('initial_roll'),
                'initial_pitch': LaunchConfiguration('initial_pitch'),
                'initial_yaw': LaunchConfiguration('initial_yaw'),
                'map_leaf_size': LaunchConfiguration('map_leaf_size'),
                'map_crop_size': LaunchConfiguration('map_crop_size'),
                'scan_leaf_size': LaunchConfiguration('scan_leaf_size'),
                'ndt_resolution': LaunchConfiguration('ndt_resolution'),
                'transformation_epsilon': LaunchConfiguration('transformation_epsilon'),
                'step_size': LaunchConfiguration('step_size'),
                'max_iterations': LaunchConfiguration('max_iterations'),
                'ndt_num_threads': LaunchConfiguration('ndt_num_threads'),
                'ndt_search_method': LaunchConfiguration('ndt_search_method'),
                'max_path_poses': LaunchConfiguration('max_path_poses'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
