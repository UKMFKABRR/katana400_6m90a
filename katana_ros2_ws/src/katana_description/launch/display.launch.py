"""Show a Katana model in RViz2 with joint sliders (no robot needed).

    ros2 launch katana_description display.launch.py
    ros2 launch katana_description display.launch.py katana_type:=katana_450_6m90a
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    katana_type = LaunchConfiguration('katana_type')
    pkg = FindPackageShare('katana_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', [katana_type, '_with_controlbox.urdf.xacro']])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('katana_type',
                              default_value=os.environ.get('KATANA_TYPE', 'katana_400_6m90G')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'katana.rviz'])]),
    ])
