from glob import glob

from setuptools import find_packages, setup

package_name = 'sim2real_drivers'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'conformance']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Takeshi Miura',
    maintainer_email='maintainer@example.com',
    description='Driver nodes (mock) and ROS-independent safety parts for the diff-drive vehicle and the inverted pendulum.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'diffdrive_driver = sim2real_drivers.nodes:diffdrive_main',
            'pendulum_driver = sim2real_drivers.nodes:pendulum_main',
        ],
    },
)
