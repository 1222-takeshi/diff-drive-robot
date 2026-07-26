from setuptools import setup
import os
from glob import glob

package_name = 'ddr_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='takeshimiura',
    maintainer_email='takeshimiura@users.noreply.github.com',
    description='Bringup launch for differential drive robot',
    license='MIT',
    entry_points={'console_scripts': []},
)
