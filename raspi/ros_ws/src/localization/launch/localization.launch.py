from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command

def generate_launch_description():
    return LaunchDescription([
        # 引数宣言
        DeclareLaunchArgument('map', default_value='/home/mizuno/ros_ws/src/localization/maps/map.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # Map Server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'yaml_filename': LaunchConfiguration('map')
            }]
        ),

        # AMCL
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
                '/home/mizuno/ros_ws/src/localization/config/amcl.yaml'
            ]
        ),

        # robot_state_publisher（URDFからTFを発行）
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'robot_description': Command(['xacro ', '/home/mizuno/ros_ws/src/localization/urdf/robot.urdf.xacro'])
            }]
        ),

        # Lifecycle Manager（map_serverとamclを管理）
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': True,
                'node_names': ['map_server', 'amcl']
            }]
        )
    ])

