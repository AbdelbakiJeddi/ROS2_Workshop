import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'py_example'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abok',
    maintainer_email='jeddiabdelbaki3@gmail.com',
    description='ROS 2 examples: topics, parameters, launch files, and services',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'talker = py_example.simple_publisher:main',
            'listener = py_example.simple_subscriber:main',
            'talker_params = py_example.publisher_param:main',
            'add_two_ints_server = py_example.service_server:main',
            'add_two_ints_client = py_example.service_client:main',
        ],
    },
)
