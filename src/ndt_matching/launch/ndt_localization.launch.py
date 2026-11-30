from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pcd_path = LaunchConfiguration('pcd_path')
    rviz_config = LaunchConfiguration('rviz_config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'pcd_path',
            default_value='/home/yokota-dev-pc/dev/hakuou_robotics_work/map_optimized.pcd',
            description='PCD map loaded directly by NDT and the visualization publisher',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('ndt_matching'), 'config', 'ndt_view.rviz'
            ]),
            description='RViz configuration file',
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
        DeclareLaunchArgument('scan_leaf_size', default_value='0.5'),
        DeclareLaunchArgument('ndt_resolution', default_value='2.0'),
        DeclareLaunchArgument('transformation_epsilon', default_value='0.01'),
        DeclareLaunchArgument('step_size', default_value='1.0'),
        DeclareLaunchArgument('max_path_poses', default_value='5000'),
        DeclareLaunchArgument('max_iterations', default_value='5'),
        DeclareLaunchArgument('ndt_num_threads', default_value='8'),
        DeclareLaunchArgument('ndt_search_method', default_value='DIRECT7'),
        Node(
            package='points_map_publisher',
            executable='points_map_publisher_node',
            name='points_map_publisher',
            output='screen',
            parameters=[{
                'pcd_path': pcd_path,
                'frame_id': 'map',
                'topic': '/points_map',
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
        Node(
            package='ndt_matching',
            executable='ndt_matching_node',
            name='ndt_matching',
            output='screen',
            parameters=[{
                'map_pcd': pcd_path,
                'lidar_topic': LaunchConfiguration('lidar_topic'),
                'map_frame': 'map',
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
                'max_path_poses': LaunchConfiguration('max_path_poses'),
                'ndt_num_threads': LaunchConfiguration('ndt_num_threads'),
                'ndt_search_method': LaunchConfiguration('ndt_search_method'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
