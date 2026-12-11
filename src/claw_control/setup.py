from glob import glob
from setuptools import setup

package_name = 'claw_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='claw team',
    maintainer_email='you@example.com',
    description='Claw machine control nodes',
    license='MIT',
    entry_points={'console_scripts': [
        'gantry_motion_server = claw_control.gantry_motion_server:main',
        'gripper_server = claw_control.gripper_server:main',
        'claw_task_manager = claw_control.claw_task_manager:main',
        'claw_keyboard = claw_control.claw_keyboard:main',
    ]},
)
