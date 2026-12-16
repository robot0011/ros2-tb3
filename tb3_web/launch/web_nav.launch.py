"""Headless Nav2 + web dashboard stack (no Gazebo GUI or RViz needed).

Convenience launch for WSL setups where the X/Wayland GUI is unavailable:
starts ``tb3_nav`` headless with the camera bridge enabled, then brings up
``tb3_web`` (rosbridge, web_video_server and the static dashboard).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav_launch = os.path.join(
        get_package_share_directory('tb3_nav'), 'launch', 'nav.launch.py')
    web_launch = os.path.join(
        get_package_share_directory('tb3_web'), 'launch', 'web.launch.py')

    camera = LaunchConfiguration('camera')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch),
        launch_arguments={
            'gui': 'false',
            'rviz': 'false',
            'camera': camera,
            'map': map_yaml,
            'params_file': params_file,
        }.items(),
    )

    web = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(web_launch),
        launch_arguments={
            'host': LaunchConfiguration('host'),
            'rosbridge_port': LaunchConfiguration('rosbridge_port'),
            'video_port': LaunchConfiguration('video_port'),
            'web_port': LaunchConfiguration('web_port'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera',
            default_value='true',
            description='Bridge the Waffle Pi camera for the MJPEG panel',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(
                get_package_share_directory('tb3_slam'),
                'maps', 'tb3_world.yaml'),
            description='Map yaml passed through to tb3_nav',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                get_package_share_directory('tb3_nav'),
                'config', 'nav2_params.yaml'),
            description='Nav2 parameter file passed through to tb3_nav',
        ),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('video_port', default_value='8080'),
        DeclareLaunchArgument('web_port', default_value='8000'),
        nav,
        web,
    ])
