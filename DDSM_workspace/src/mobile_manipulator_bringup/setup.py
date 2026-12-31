import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mobile_manipulator_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'ui'), glob('ui/*')),
        (os.path.join('lib', package_name), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='DESABOINASRISATHWIK',
    maintainer_email='ai24btech11007@iith.ac.in',
    description='Bring-up, mission coordination, perception and evaluation for the four-wheel + SO-101 mobile manipulator.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'language_mission = mobile_manipulator_bringup.language_mission:main',
            'mission_coordinator = mobile_manipulator_bringup.mission_coordinator:main',
            'object_detector = mobile_manipulator_bringup.object_detector:main',
            'gazebo_odometry = mobile_manipulator_bringup.gazebo_odometry:main',
            'odom_calibration = mobile_manipulator_bringup.odom_calibration:main',
            'tf_audit = mobile_manipulator_bringup.tf_audit:main',
            'stability_report = mobile_manipulator_bringup.stability_report:main',
            'system_smoke_test = mobile_manipulator_bringup.system_smoke_test:main',
            'evaluate = mobile_manipulator_bringup.evaluate:main',
        ],
    },
)
