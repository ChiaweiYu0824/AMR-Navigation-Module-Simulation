from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('amr_pkg'))
    common = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    mapped = dict(common, map=LaunchConfiguration('map'))
    localized = dict(mapped,
                     initial_x=ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
                     initial_y=ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
                     initial_yaw_deg=ParameterValue(LaunchConfiguration('initial_yaw_deg'), value_type=float))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(share / 'maps/demo_site.yaml')), #改預設啟動地圖的路徑
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('scan_matching', default_value='true'),
        Node(package='amr_pkg', executable='amr_lidar_filter', output='screen', parameters=[mapped]),
        Node(package='amr_pkg', executable='localizer', output='screen', parameters=[localized, {'scan_matching': LaunchConfiguration('scan_matching')}]),
        Node(package='amr_pkg', executable='map_server', output='screen', parameters=[mapped]),
        Node(package='amr_pkg', executable='pose_tracker', output='screen', parameters=[common]),
        Node(package='amr_pkg', executable='navigator', output='screen',
             parameters=[mapped, {'auto_start': False}], remappings=[('/cmd_vel', '/cmd_vel_raw')]),
        Node(package='amr_pkg', executable='amr_cmd_watchdog', output='screen', parameters=[common]),
        Node(package='rviz2', executable='rviz2', name='rviz_lite_navigation',
             condition=IfCondition(LaunchConfiguration('rviz')), parameters=[common],
             arguments=['-d', str(share / 'rviz/navigation.rviz')], output='screen'),
    ])
