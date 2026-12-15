import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
  
    pkg_dir = get_package_share_directory('amr_slam')
    
    cartographer_config_dir = os.path.join(pkg_dir, 'config')
    rviz_config_file = os.path.join(pkg_dir, 'rviz', 'slam.rviz')
    
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'qos_overrides./scan.reliability': 'best_effort',
                'qos_overrides./scan.durability': 'volatile',
            }],
            arguments=[
                '-configuration_directory', cartographer_config_dir,
                '-configuration_basename', 'cartographer.lua'
            ],
            remappings=[
                ('/scan', '/scan')
            ]
        ),
        
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time
            }],
            arguments=[
                '-resolution', '0.025',
                '-publish_period_sec', '1.0'
            ]
        ),
        
        Node(
            package='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file],
            parameters=[{
                'use_sim_time': use_sim_time,
                'qos_overrides./scan.reliability': 'best_effort',
                'qos_overrides./scan.durability': 'volatile',
            }]
        )
    ])
