import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))


def _urdf_path():
    cand = os.path.join(HERE, '..', '..', 'so101_description', 'urdf', 'so101.urdf')
    if os.path.exists(cand):
        return cand
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('so101_description'), 'urdf', 'so101.urdf')


@pytest.fixture(scope='session')
def chain():
    from so101_manipulation.kinematics import KinematicChain
    return KinematicChain.from_file(_urdf_path())
