from glob import glob

from setuptools import find_packages, setup

package_name = 'lidar_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ron Shaked',
    maintainer_email='91702028+RonShk@users.noreply.github.com',
    description='Finds the car on a prebuilt LiDAR map with KISS-ICP and MapClosures, and builds and scores those maps',
    license='MIT License',
    entry_points={
        'console_scripts': [
            'lidar_localization_node = lidar_localization.ros.node:main',
            'build_map = lidar_localization.tools.build_map:main',
            'evaluate = lidar_localization.tools.evaluate:main',
        ],
    },
)
