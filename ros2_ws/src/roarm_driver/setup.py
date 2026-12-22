from glob import glob
from setuptools import setup

package_name = 'roarm_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='frankt',
    description='Serial driver for the Waveshare RoArm-M3',
    license='MIT',
    entry_points={'console_scripts': ['driver = roarm_driver.driver_node:main',
                                  'teleop = roarm_driver.teleop_node:main']},
)
