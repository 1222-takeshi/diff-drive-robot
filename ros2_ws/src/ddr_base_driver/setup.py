from setuptools import setup

package_name = 'ddr_base_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/base_driver.launch.py']),
        ('share/' + package_name + '/config', ['config/params.yaml', 'config/params_sim.yaml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='takeshimiura',
    maintainer_email='takeshimiura@users.noreply.github.com',
    description='Pico serial bridge for differential drive robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'base_driver_node = ddr_base_driver.base_driver_node:main',
        ],
    },
)
