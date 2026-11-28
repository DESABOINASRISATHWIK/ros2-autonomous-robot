import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from mobile_manipulator_bringup.docking import front_face, simulate_wall_scan  # noqa: E402


@pytest.mark.parametrize('dist,phi', [(0.10, 0.0), (0.5, 0.1), (0.3, -0.15), (1.0, 0.05)])
def test_front_face_recovers_distance_and_angle(dist, phi):
    r, amin, inc = simulate_wall_scan(dist, phi, noise=0.003)
    d, p = front_face(r, amin, inc, 0.06, 10.0)
    # distance is measured along the sensor x axis: dist / cos(phi)
    assert d == pytest.approx(dist / math.cos(phi), abs=0.01)
    assert p == pytest.approx(phi, abs=math.radians(1.5))


def test_no_surface_returns_none():
    r = np.full(381, np.inf)
    assert front_face(r, -1.65, 3.3 / 380, 0.06, 10.0) == (None, 0.0)
