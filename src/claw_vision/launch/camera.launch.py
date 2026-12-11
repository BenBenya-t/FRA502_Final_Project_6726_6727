"""Real webcam + snack_aligner:  ros2 launch claw_vision camera.launch.py video_device:=/dev/video0
View the result:  ros2 run rqt_image_view rqt_image_view /vision/debug_image
snack_aligner takes the JPEG stream /camera/image_raw/compressed (needs ros-jazzy-image-transport-plugins)
Lower resolution if the frame rate is low:  ... width:=640 height:=360
Exposure / white balance are locked with v4l2-ctl 3 s after usb_cam starts (usb_cam itself
turns auto back on):  ... exposure:=80 white_balance:=3500   (lock_exposure:=false = leave auto)
In Gazebo, skip usb_cam:  ros2 launch claw_vision camera.launch.py sim:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg_dir = os.path.join(get_package_share_directory('claw_vision'), 'config')
    cfg = os.path.join(cfg_dir, 'snack_aligner.yaml')            # real camera
    cfg_sim = os.path.join(cfg_dir, 'snack_aligner_sim.yaml')    # Gazebo
    sim = LaunchConfiguration('sim')
    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('width', default_value='1280'),
        DeclareLaunchArgument('height', default_value='720'),
        DeclareLaunchArgument('fps', default_value='15.0'),
        DeclareLaunchArgument('lock_exposure', default_value='true'),
        DeclareLaunchArgument('exposure', default_value='100',
                              description='exposure_time_absolute, 0.1 ms units: use 100/200/300 '
                                          '(multiples of 10 ms) so 50 Hz room lights do not flicker'),
        DeclareLaunchArgument('white_balance', default_value='3500', description='kelvin, 2800-6500'),
        DeclareLaunchArgument('camera_info_url', default_value='',
                              description='file:///path/to/camera.yaml from tools/calibrate_camera.py'),
        Node(package='usb_cam', executable='usb_cam_node_exe', name='usb_cam',
             condition=UnlessCondition(sim),
             parameters=[{'video_device': LaunchConfiguration('video_device'),
                          'image_width': ParameterValue(LaunchConfiguration('width'), value_type=int),
                          'image_height': ParameterValue(LaunchConfiguration('height'), value_type=int),
                          'framerate': ParameterValue(LaunchConfiguration('fps'), value_type=float),
                          'pixel_format': 'mjpeg2rgb', 'frame_id': 'camera_optical_frame',
                          'camera_name': 'claw_camera',
                          'camera_info_url': LaunchConfiguration('camera_info_url')}],
             remappings=[('image_raw', '/camera/image_raw'), ('camera_info', '/camera/camera_info'),
                         ('image_raw/compressed', '/camera/image_raw/compressed')]),
        TimerAction(period=3.0, condition=IfCondition(PythonExpression(
            ["'", sim, "' != 'true' and '", LaunchConfiguration('lock_exposure'), "' == 'true'"])), actions=[
            ExecuteProcess(output='screen', cmd=[
                'v4l2-ctl', '-d', LaunchConfiguration('video_device'),
                '-c', 'power_line_frequency=1',
                '-c', 'auto_exposure=1',
                '-c', ['exposure_time_absolute=', LaunchConfiguration('exposure')],
                '-c', 'exposure_dynamic_framerate=0',
                '-c', 'white_balance_automatic=0',
                '-c', ['white_balance_temperature=', LaunchConfiguration('white_balance')]])]),
        Node(package='claw_vision', executable='snack_aligner', condition=UnlessCondition(sim),
             parameters=[cfg]),
        Node(package='claw_vision', executable='snack_aligner', condition=IfCondition(sim),
             parameters=[cfg_sim, {'use_sim_time': True}]),
    ])
