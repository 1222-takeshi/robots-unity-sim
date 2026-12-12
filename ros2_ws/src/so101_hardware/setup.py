from glob import glob

from setuptools import find_packages, setup

package_name = 'so101_hardware'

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
    description='SO-101 STS3215 joint driver with a mock bus.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'so101_driver = so101_hardware.node:main',
            'so101_scan = so101_hardware.scan:main',
        ],
    },
)
