"""Gazebo Harmonic simulation of the claw machine.

  ros2 launch claw_gazebo sim.launch.py            # Gazebo + bridge + gz_claw_hw
  ros2 launch claw_gazebo sim.launch.py rviz:=true # + RViz

Then the PC nodes (gantry_motion_server, gripper_server, claw_task_manager) run unchanged.
Quick test without them:
  ros2 topic pub --once /gantry/home_cmd std_msgs/msg/Empty
  ros2 topic pub --once /gripper/cmd_angle std_msgs/msg/Float32 "{data: 0.7}"
  ros2 topic pub --once /gantry/cmd_position geometry_msgs/msg/Point "{x: -0.05, y: 0.05, z: -0.13}"
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('claw_description')
    gz_share = get_package_share_directory('claw_gazebo')
    xacro_file = os.path.join(desc_share, 'urdf', 'claw_machine.urdf.xacro')
    world = os.path.join(gz_share, 'worlds', 'claw_world.sdf')
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' sim:=true']), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        # lets Gazebo resolve package://claw_description/meshes/...
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world}'}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'claw_machine', '-z', '0.0']),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(gz_share, 'config', 'gz_bridge.yaml'),
                          'use_sim_time': True}]),

        Node(package='claw_gazebo', executable='gz_claw_hw', output='screen',
             parameters=[{'use_sim_time': True,
                          'home_x': 0.097, 'home_y': -0.0965,   # home = above the chute
                          'start_at_home': True}]),

        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(desc_share, 'rviz', 'claw.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
