from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument(
            'drivable_topic', default_value='/traversability/drivable_points'),
        DeclareLaunchArgument(
            'obstacle_topic', default_value='/traversability/obstacle_points'),
        DeclareLaunchArgument(
            'unknown_topic', default_value='/traversability/unknown_points'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('grid_size', default_value='0.5'),
        DeclareLaunchArgument('obstacle_height_threshold', default_value='0.25'),
        DeclareLaunchArgument('min_points_per_cell', default_value='5'),
        DeclareLaunchArgument('use_ground_ransac', default_value='true'),
        DeclareLaunchArgument('ground_distance_threshold', default_value='0.15'),
        DeclareLaunchArgument('ground_angle_tolerance', default_value='20.0'),
        DeclareLaunchArgument('ransac_max_iterations', default_value='100'),
        DeclareLaunchArgument('ransac_min_inliers', default_value='50'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('traversability_detection'),
                'config',
                'traversability.rviz',
            ]),
        ),
        Node(
            package='traversability_detection',
            executable='traversability_detection_node',
            name='traversability_detection',
            output='screen',
            parameters=[{
                'input_topic': LaunchConfiguration('input_topic'),
                'drivable_topic': LaunchConfiguration('drivable_topic'),
                'obstacle_topic': LaunchConfiguration('obstacle_topic'),
                'unknown_topic': LaunchConfiguration('unknown_topic'),
                'grid_size': LaunchConfiguration('grid_size'),
                'obstacle_height_threshold': LaunchConfiguration('obstacle_height_threshold'),
                'min_points_per_cell': LaunchConfiguration('min_points_per_cell'),
                'use_ground_ransac': LaunchConfiguration('use_ground_ransac'),
                'ground_distance_threshold': LaunchConfiguration('ground_distance_threshold'),
                'ground_angle_tolerance': LaunchConfiguration('ground_angle_tolerance'),
                'ransac_max_iterations': LaunchConfiguration('ransac_max_iterations'),
                'ransac_min_inliers': LaunchConfiguration('ransac_min_inliers'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
