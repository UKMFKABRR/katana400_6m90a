"""Katana driver + motion-program GUI (+ RViz2): circle, figure 8, square, teach & playback.

    export KATANA_TYPE=katana_400_6m90G
    ros2 launch katana_motion katana_motion.launch.py simulation:=true   # no robot needed
    ros2 launch katana_motion katana_motion.launch.py                    # real arm on 192.168.1.1

This includes the unchanged katana.launch.py, so all its arguments work here too.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    katana_share = get_package_share_directory('katana')
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(katana_share, 'launch', 'katana.launch.py')),
        launch_arguments={
            'katana_type': LaunchConfiguration('katana_type'),
            'simulation': LaunchConfiguration('simulation'),
            'ip': LaunchConfiguration('ip'),
            'rviz': LaunchConfiguration('rviz'),
        }.items())

    gui = Node(package='katana_motion', executable='katana_motion_gui', name='katana_motion', output='screen',
               parameters=[os.path.join(katana_share, 'config', 'katana_arm_controllers.yaml')])

    return LaunchDescription([
        DeclareLaunchArgument('katana_type', default_value=os.environ.get('KATANA_TYPE', 'katana_400_6m90G')),
        DeclareLaunchArgument('simulation', default_value='false', description='true = no hardware needed'),
        DeclareLaunchArgument('ip', default_value='192.168.1.1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        driver,
        gui,
    ])
