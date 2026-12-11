"""RViz preview with sliders: ros2 launch claw_description display.launch.py"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('claw_description')
    xacro_file = os.path.join(share, 'urdf', 'claw_machine.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' sim:=false']), value_type=str)

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'claw.rviz')]),
    ])
