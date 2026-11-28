from setuptools import setup
import os
from glob import glob

package_name = 'ddr_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='takeshimiura',
    maintainer_email='takeshimiura@users.noreply.github.com',
    description='SLAM and Nav2 configuration for differential drive robot',
    license='MIT',
    entry_points={'console_scripts': [
        'synthetic_grid_node = ddr_navigation.synthetic_grid_node:main',
        'go_to_goal_node = ddr_navigation.go_to_goal_node:main',
    ]},
)
