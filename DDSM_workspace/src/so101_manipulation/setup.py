import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'so101_manipulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('lib', package_name), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='DESABOINASRISATHWIK',
    maintainer_email='ai24btech11007@iith.ac.in',
    description='SO-101 kinematics (FK/IK/Jacobian), trajectory generation, collision checks, '
                'grasp planning and ROS 2 nodes for controller tests and pick-and-place.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'arm_smoke_test = so101_manipulation.arm_smoke_test:main',
            'pick_place_demo = so101_manipulation.pick_place_demo:main',
            'workspace_report = so101_manipulation.workspace_report:main',
        ],
    },
)
