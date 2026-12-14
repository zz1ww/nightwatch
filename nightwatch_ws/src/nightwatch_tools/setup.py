from glob import glob
from setuptools import setup

package_name = 'nightwatch_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='P6',
    maintainer_email='p6@team.local',
    description='工具',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fake_publisher = nightwatch_tools.fake_publisher:main',
            'label_room = nightwatch_tools.label_room:main',
            'check_zones = nightwatch_tools.check_zones:main',
        ],
    },
)
