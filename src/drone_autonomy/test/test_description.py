"""The controller constants must match the robot description."""

import re
import subprocess

from drone_autonomy.attitude_control import Gains
import pytest


def test_mass_matches_xacro():
    packages = pytest.importorskip('ament_index_python.packages')
    share = packages.get_package_share_directory('drone_description')
    urdf = subprocess.run(
        ['xacro', share + '/urdf/drone.urdf.xacro'],
        check=True, capture_output=True, text=True).stdout
    mass = sum(float(m) for m in re.findall(r'<mass value="([^"]+)"', urdf))
    assert abs(mass - Gains().mass) < 0.001
