from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_pkg'
nodes = [
    'amr_cmd_watchdog', 'amr_lidar_filter', 'localizer',
    'map_server', 'navigator', 'pose_tracker',
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    entry_points={'console_scripts': [
        'main = amr_pkg.main:main',
        *[f'{node} = amr_pkg.navigation.{node}:main' for node in nodes],
    ]},
)
