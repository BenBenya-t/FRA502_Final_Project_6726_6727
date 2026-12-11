from glob import glob
from setuptools import setup

package_name = 'claw_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='claw team',
    maintainer_email='you@example.com',
    description='Gazebo simulation of the snack claw machine',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gz_claw_hw = claw_gazebo.gz_claw_hw:main',
        ],
    },
)
