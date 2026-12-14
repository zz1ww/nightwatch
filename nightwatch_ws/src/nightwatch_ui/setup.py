from glob import glob
from setuptools import setup

package_name = 'nightwatch_ui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='P0',
    maintainer_email='p0@team.local',
    description='界面模块',
    license='MIT',
    entry_points={
        'console_scripts': [
            'server = nightwatch_ui.server:main',
        ],
    },
)
