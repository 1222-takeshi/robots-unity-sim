from setuptools import find_packages, setup

package_name = 'so101_rl_env'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Takeshi Miura',
    maintainer_email='maintainer@example.com',
    description='Lightweight kinematics-only RL environment for SO-101.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'so101_rl_measure = so101_rl_env.measure:main',
            'so101_rl_train = so101_rl_env.train_reach:main',
            'so101_rl_eval = so101_rl_env.eval_reach:main',
            'so101_il_train_act = so101_rl_env.train_act:main',
            'so101_il_eval_act = so101_rl_env.eval_act:main',
        ],
    },
)
