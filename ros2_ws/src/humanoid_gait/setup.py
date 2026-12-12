from glob import glob

from setuptools import find_packages, setup

package_name = 'humanoid_gait'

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
    description='Biped gait generation node skeleton: '
                '/cmd_vel -> /joint_commands for the humanoid leg joints, '
                'with the gait generation behind insertion points.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'humanoid_gait_node = humanoid_gait.gait_node:main',
        ],
    },
)
