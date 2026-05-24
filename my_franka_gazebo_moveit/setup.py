from glob import glob

from setuptools import find_packages, setup

package_name = 'my_franka_gazebo_moveit'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/fr3_gazebo_with_controller_moveit.launch.py']),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Simone Cirelli',
    maintainer_email='simone.cirelli01@gmail.com',
    description='Integrated Gazebo and MoveIt launch for Franka robots',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'move_robot_basic = my_franka_gazebo_moveit.move_robot_basic:main',
            'move_robot_interactive = my_franka_gazebo_moveit.move_robot_interactive:main',
        ],
    },
)
