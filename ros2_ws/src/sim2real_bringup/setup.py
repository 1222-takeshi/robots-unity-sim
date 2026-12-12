from glob import glob

from setuptools import find_packages, setup

package_name = 'sim2real_bringup'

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
    description='Common entry point: robot x mode (sim|mock|real|replay), public-graph capture and clock guard.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'graph_probe = sim2real_bringup.graph_probe:main',
            'graph_diff = sim2real_bringup.graph:main',
            'clock_guard = sim2real_bringup.clock_guard:main',
        ],
    },
)
