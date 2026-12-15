import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context, share):
    source = Path(LaunchConfiguration('world').perform(context)).expanduser().resolve()
    root = ET.parse(source).getroot()
    world = root.find('world')
    if world is None:
        raise RuntimeError('Invalid World')
    x = float(LaunchConfiguration('spawn_x').perform(context))
    y = float(LaunchConfiguration('spawn_y').perform(context))
    z = float(LaunchConfiguration('spawn_z').perform(context))
    yaw = 0.0
    state = world.find('state')
    models = state.findall('model') if state is not None else world.findall('model')
    for model in models:
        if model.get('name') != 'amr':
            continue
        values = [float(value) for value in (model.findtext('pose') or '').split()]
        if len(values) == 6:
            x, y, z, yaw = values[0], values[1], values[2], values[5]
        break
    for model in list(world.findall('model')):
        if model.get('name') == 'amr':
            world.remove(model)
    if state is not None:
        world.remove(state)
    fd, path = tempfile.mkstemp(prefix='amr_sim_', suffix='.world')
    os.close(fd)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    description = subprocess.check_output([
        'xacro', str(share / 'urdf/amr.urdf'),
        f"physical_wheels:={LaunchConfiguration('physical_wheels').perform(context)}",
        f"camera_enabled:={LaunchConfiguration('camera').perform(context)}",
    ], text=True).replace('__CONTROL_CONFIG__', str(share / 'config/control.yaml'))
    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-entity', 'amr', '-topic', 'robot_description', '-x', str(x),
                   '-y', str(y), '-z', str(z), '-Y', str(yaw), '-timeout', '90'])
    broadcaster = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '90'])
    wheels = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['wheel_effort_controller', '--controller-manager-timeout', '90'])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('gazebo_ros')) / 'launch/gazebo.launch.py')),
        launch_arguments={'world': path, 'gui': LaunchConfiguration('gui'), 'verbose': 'true'}.items())
    return [
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[{'robot_description': description, 'use_sim_time': True}]),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=lambda event, _: [broadcaster] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Model spawn failed'))])),
        RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=lambda event, _: [wheels] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Controller initialization failed'))])),
        spawn,
        Node(package='amr_sim', executable='cmd_vel_to_wheel.py', output='screen', parameters=[{'use_sim_time': True, 'use_ground_truth_odom': True}]),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('amr_sim'))
    models = Path.home() / '.gazebo/amr_sim_models'
    models.mkdir(parents=True, exist_ok=True)
    alias = models / 'amr_sim'
    if alias.is_symlink() and alias.resolve() != share.resolve():
        alias.unlink()
    if not alias.exists():
        alias.symlink_to(share, target_is_directory=True)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=str(share / 'worlds/amr.world')),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.03'),
        DeclareLaunchArgument('physical_wheels', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', str(models)),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', str(share) + ':/usr/share/gazebo-11:' + os.environ.get('GAZEBO_RESOURCE_PATH', '')),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('ALSOFT_DRIVERS', 'null'),
        OpaqueFunction(function=start, args=[share]),
    ])
