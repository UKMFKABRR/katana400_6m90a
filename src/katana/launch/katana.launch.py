"""ROS 2 replacement for `roslaunch katana katana.launch`.

Starts robot_state_publisher (URDF from katana_description) and the katana driver node.

    export KATANA_TYPE=katana_400_6m90G
    ros2 launch katana katana.launch.py                    # real arm on 192.168.1.1
    ros2 launch katana katana.launch.py simulation:=true   # no arm needed
    ros2 launch katana katana.launch.py rviz:=true         # also open RViz2
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

# KNI configuration file of each arm type (same as the ROS 1 katana_<type>.launch files)
KNI_CONFIG = {
    'katana_400_6m90G': 'configfiles400/katana6M90G.cfg',
    'katana_400_6m180': 'configfiles400/katana6M180.cfg',
    'katana_450_6m90a': 'configfiles450/katana6M90A_G.cfg',
    'katana_450_6m90b': 'configfiles450/katana6M90B_G.cfg',
}


def launch_setup(context):
    katana_type = LaunchConfiguration('katana_type').perform(context)
    if katana_type not in KNI_CONFIG:
        raise RuntimeError(f'Unsupported katana_type "{katana_type}". Use one of: {", ".join(KNI_CONFIG)}')

    description_dir = get_package_share_directory('katana_description')
    xacro_file = os.path.join(description_dir, 'urdf', f'{katana_type}_with_controlbox.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    kni_cfg = os.path.join(get_package_share_directory('kni'), 'KNI_4.3.0', KNI_CONFIG[katana_type])
    controllers_yaml = os.path.join(get_package_share_directory('katana'), 'config', 'katana_arm_controllers.yaml')
    rviz_cfg = os.path.join(description_dir, 'rviz', 'katana.rviz')

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='katana', executable='katana', name='katana', output='screen',
             parameters=[controllers_yaml, {
                 'robot_description': robot_description,
                 'katana_type': katana_type,
                 'config_file_path': kni_cfg,
                 'simulation': ParameterValue(LaunchConfiguration('simulation'), value_type=bool),
                 'ip': LaunchConfiguration('ip'),
             }]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('katana_type', default_value=os.environ.get('KATANA_TYPE', 'katana_400_6m90G'),
                              description='Arm type, defaults to $KATANA_TYPE'),
        DeclareLaunchArgument('simulation', default_value='false',
                              description='true = simulated arm, no hardware needed'),
        DeclareLaunchArgument('ip', default_value='192.168.1.1', description='IP address of the Katana'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz2'),
        OpaqueFunction(function=launch_setup),
    ])
