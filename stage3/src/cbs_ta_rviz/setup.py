from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'cbs_ta_rviz'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='w1nterz',
    maintainer_email='w1nterz@todo.todo',
    description='CBS-TA trajectory synchronized replay node for RViz2',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'replay_node = cbs_ta_rviz.replay_node:main',
        ],
    },
)
