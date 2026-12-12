from glob import glob

from setuptools import find_packages, setup

package_name = 'so101_joint_commander'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Takeshi Miura',
    maintainer_email='maintainer@example.com',
    description='Sends SO-101 joint targets to /joint_commands.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'send_joint_targets = so101_joint_commander.send_joint_targets:main',
        ],
    },
)
