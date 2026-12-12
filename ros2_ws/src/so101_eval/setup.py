from glob import glob

from setuptools import find_packages, setup

package_name = 'so101_eval'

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
    description='Step-response evaluation for the SO-101 simulation.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'eval_step_response = so101_eval.eval_step_response:main',
            'analyze = so101_eval.analyze:main',
            'compare = so101_eval.compare:main',
        ],
    },
)
