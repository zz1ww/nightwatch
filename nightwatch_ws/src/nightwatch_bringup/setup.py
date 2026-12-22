from glob import glob
from setuptools import setup

package_name = 'nightwatch_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='P1',
    maintainer_email='p1@team.local',
    description='启动与配置',
    license='MIT',
    entry_points={
        'console_scripts': [
            'odom2tf = nightwatch_bringup.odom2tf:main',
        ],
    },
)
