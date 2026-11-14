import os
from glob import glob
from setuptools import setup

package_name = 'amr_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AMR Student',
    maintainer_email='student@example.com',
    description='Waypoint, branching-corridor and coverage navigation for a differential-drive AMR',
    license='MIT',
    entry_points={
        'console_scripts': [
            'waypoint_navigator = amr_navigation.waypoint_navigator_node:main',
            'coverage_navigator = amr_navigation.coverage_navigator_node:main',
            'bno055_mag_sim = amr_navigation.bno055_sim_node:main',
            'ultrasonic_converter = amr_navigation.ultrasonic_converter_node:main',
        ],
    },
)
