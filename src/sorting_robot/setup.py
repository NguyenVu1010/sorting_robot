# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Setup file for sorting_robot package."""

import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'sorting_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='todo',
    maintainer_email='todo@todo.com',
    description='Simulation and control nodes for the sorting robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'conveyor_simulation_node = sorting_robot.simulation.conveyor_simulation_node:main',
            'product_manager_node = sorting_robot.simulation.product_manager_node:main',
            'scene_builder_node = sorting_robot.simulation.scene_builder_node:main',
            'velocity_kinematics_node = sorting_robot.control.velocity_kinematics_node:main',
            'gripper_controller_node = sorting_robot.control.gripper_controller_node:main',
            'pick_place_executor = sorting_robot.control.pick_place_executor:main',
            'sorting_logic_node = sorting_robot.control.sorting_logic_node:main',
            'attached_object_manager = sorting_robot.control.attached_object_manager:main',
            'classify_product_node = sorting_robot.control.classify_product_node:main',
        ],
    },
)
