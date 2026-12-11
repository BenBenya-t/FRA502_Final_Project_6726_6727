"""Motion server + gripper server + task manager (+ camera / snack_aligner).

  ros2 launch claw_control control.launch.py sim:=true      # on top of claw_gazebo sim.launch.py
  ros2 launch claw_control control.launch.py                 # real machine (micro-ROS agent running)
  ros2 run claw_control claw_keyboard                        # other terminal: type "2 3" + Enter
  ros2 service call /claw/pick_at claw_interfaces/srv/PickAt "{col: 2, row: 3}"   # same, without keyboard
  ros2 service call /claw/start std_srvs/srv/Trigger          # pick every cell in turn (test)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = os.path.join(get_package_share_directory('claw_control'), 'config')
    sim = LaunchConfiguration('sim')
    # sim:=true -> claw_params.yaml (Gazebo)   sim:=false -> claw_params_real.yaml (STM32 firmware)
    cfg = PythonExpression(["'" + share + "/claw_params.yaml' if '", sim, "' == 'true' else '"
                            + share + "/claw_params_real.yaml'"])
    st = {'use_sim_time': ParameterValue(sim, value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('camera', default_value='true',
                              description='false = camera + snack_aligner run on another laptop'),
        Node(package='claw_control', executable='gantry_motion_server', parameters=[cfg, st], output='screen'),
        Node(package='claw_control', executable='gripper_server', parameters=[cfg, st], output='screen'),
        Node(package='claw_control', executable='claw_task_manager', parameters=[cfg, st], output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('claw_vision'), 'launch', 'camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('camera')),
            launch_arguments={'sim': sim, 'video_device': LaunchConfiguration('video_device'),
                              'camera_info_url': LaunchConfiguration('camera_info_url')}.items()),
    ])
