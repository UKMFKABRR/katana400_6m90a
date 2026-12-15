"""ROS 2 replacement for `roslaunch katana_teleop katana_teleop_key.launch`.

Keyboard input needs a real terminal, so prefer running the node directly:
    ros2 run katana_teleop katana_teleop_key
This launch file opens it in its own xterm window (sudo apt install xterm).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    controllers_yaml = os.path.join(get_package_share_directory('katana'), 'config', 'katana_arm_controllers.yaml')
    return LaunchDescription([
        Node(package='katana_teleop', executable='katana_teleop_key', name='katana_teleop_key',
             output='screen', prefix='xterm -e', parameters=[controllers_yaml]),
    ])
