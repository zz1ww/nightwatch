from glob import glob
from setuptools import setup

package_name = 'nightwatch_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='P2',
    maintainer_email='p2@team.local',
    description='感知模块',
    license='MIT',
    entry_points={
        'console_scripts': [
            'perception_node = nightwatch_perception.perception_node:main',
            'fake_scan_node = nightwatch_perception.fake_scan_node:main',
        ],
    },
)
