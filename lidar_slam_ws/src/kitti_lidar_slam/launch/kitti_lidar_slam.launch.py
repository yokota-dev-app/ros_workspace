import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    package_dir = os.path.dirname(
        os.path.dirname(os.path.realpath(__file__))
    )

    config_file = os.path.join(
        package_dir,
        'config',
        'rtabmap.yaml'
    )

    database_path = os.path.expanduser(
        '~/dev/hakuou_robotics_work/lidar_slam_ws/kitti_lidar_slam.db'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    lidar_topic = LaunchConfiguration('lidar_topic')
    frame_id = LaunchConfiguration('frame_id')

    icp_odometry = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',

        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'frame_id': frame_id,
                'expected_update_rate': 15.0,
            }
        ],

        remappings=[
            ('scan_cloud', lidar_topic),
            ('odom', 'icp_odom'),
            ('imu', 'imu_not_used'),
        ]
    )

    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',

        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'frame_id': frame_id,
                'database_path': database_path,
                'map_frame_id': 'map',
                'subscribe_scan_cloud': True,
                'subscribe_odom_info': True,
                'subscribe_rgb': False,
                'subscribe_depth': False,
            }
        ],

        remappings=[
            ('scan_cloud', lidar_topic),
            ('odom', 'icp_odom'),
            ('imu', 'imu_not_used'),
        ]
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'lidar_topic',
            default_value='/velodyne_points'
        ),

        DeclareLaunchArgument(
            'frame_id',
            default_value='velodyne'
        ),

        icp_odometry,
        rtabmap,
    ])