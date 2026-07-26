from setuptools import setup
import os
from glob import glob

package_name = 'ddr_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='takeshimiura',
    maintainer_email='takeshimiura@users.noreply.github.com',
    description='URDF description for differential drive robot',
    license='MIT',
    entry_points={'console_scripts': []},
)
