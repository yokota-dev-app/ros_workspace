from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'pcd_path',
            default_value='/home/yokota-dev-pc/dev/hakuou_robotics_work/map_optimized.pcd',
            description='Path to the PCD map',
        ),
        DeclareLaunchArgument('frame_id', default_value='map'),
        DeclareLaunchArgument('topic', default_value='/points_map'),
        Node(
            package='points_map_publisher',
            executable='points_map_publisher_node',
            name='points_map_publisher',
            output='screen',
            parameters=[{
                'pcd_path': LaunchConfiguration('pcd_path'),
                'frame_id': LaunchConfiguration('frame_id'),
                'topic': LaunchConfiguration('topic'),
            }],
        ),
    ])
