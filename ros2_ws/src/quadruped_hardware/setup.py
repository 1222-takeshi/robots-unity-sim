from glob import glob

from setuptools import find_packages, setup

package_name = 'quadruped_hardware'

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
    description='Quadruped (mini-quadruped) hardware layer: PCA9685 + MG90S '
                'driver skeleton with a motion-model mock, calibration and '
                'individual-profile resolution.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'quadruped_driver = quadruped_hardware.node:main',
        ],
    },
)
