from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'py_actions'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abok',
    maintainer_email='jeddiabdelbaki3@gmail.com',
    description='ROS 2 actions: goal, feedback, and result lifecycle demo',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'reach_goal_server = py_actions.action_server:main',
            'reach_goal_client = py_actions.action_client:main',
        ],
    },
)