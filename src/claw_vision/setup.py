from glob import glob
from setuptools import setup

package_name = 'claw_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/tools', glob('tools/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='claw team',
    maintainer_email='you@example.com',
    description='Snack detection and alignment for the claw machine',
    license='MIT',
    entry_points={'console_scripts': ['snack_aligner = claw_vision.snack_aligner:main']},
)
