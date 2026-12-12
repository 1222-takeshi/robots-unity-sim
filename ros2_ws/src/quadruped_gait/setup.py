from glob import glob

from setuptools import find_packages, setup

package_name = 'quadruped_gait'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Takeshi Miura',
    maintainer_email='maintainer@example.com',
    description='Quadruped gait generation and posture estimation nodes: '
                'a ROS 2 port of the mini-quadruped reference implementation '
                '(/cmd_vel -> /joint_commands, /imu -> /posture).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'quadruped_gait_node = quadruped_gait.gait_node:main',
            'quadruped_posture_node = quadruped_gait.posture_node:main',
        ],
    },
)
