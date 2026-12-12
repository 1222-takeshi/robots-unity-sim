from setuptools import find_packages, setup

package_name = 'sim_common_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Takeshi Miura',
    maintainer_email='maintainer@example.com',
    description='Robot-independent helpers shared by all simulated robots (/sim/reset client).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_reset = sim_common_bringup.sim_reset_cli:main',
            'fake_sim_reset = sim_common_bringup.fake_sim_reset:main',
        ],
    },
)
