# Copyright (c) 2017-2025 Anton Matosov
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest


@pytest.fixture
def urdf_file():
    """Make URDF file path."""
    package_path = get_package_share_directory('drqp_control')
    return os.path.join(package_path, 'urdf', 'drqp.urdf.xacro')


def test_urdf_file_exists(urdf_file):
    """Check if URDF file exists."""
    assert os.path.exists(urdf_file)


def test_urdf_file_is_valid(urdf_file):
    """Check if URDF file is valid."""
    with tempfile.NamedTemporaryFile(suffix='.urdf') as temp_file:
        try:
            proc = subprocess.run(
                ['xacro', urdf_file, '-o', temp_file.name],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            assert proc.returncode == 0, 'xacro failed:\n' + proc.stdout.decode()
            assert os.path.exists(temp_file.name)

            proc = subprocess.run(
                ['check_urdf', temp_file.name],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            assert proc.returncode == 0, 'check_urdf failed:\n' + proc.stdout.decode()
        finally:
            if os.path.exists(temp_file.name):
                os.remove(temp_file.name)


@pytest.fixture
def robot(urdf_file):
    """Expand the robot model."""
    result = subprocess.run(['xacro', urdf_file], capture_output=True, check=True, text=True)
    return ET.fromstring(result.stdout)


def test_robot_mass_matches_scale(robot):
    """Compare the sum of all links with the weight of the robot, batteries included."""
    masses = [float(mass.get('value')) for mass in robot.iterfind('link/inertial/mass')]

    assert min(masses) > 0
    assert sum(masses) == pytest.approx(2.550, abs=0.001)


@pytest.mark.parametrize(
    ('joint', 'center_of_mass'),
    # The center of mass of the mesh, turned by its rotation in the link.
    # The coxa servo points into the body, the others along the leg.
    [
        ('coxa', (-0.012579, 0, 0.000525)),
        ('femur', (0.012579, 0.000525, 0)),
        ('tibia', (0.012579, 0.000525, 0)),
    ],
)
def test_servo_inertial_matches_scale_and_mesh(robot, joint, center_of_mass):
    """Check the servo mass, and that its center of mass is where its mesh is."""
    links = [link for link in robot.iter('link') if link.get('name').endswith(f'_{joint}_servo')]
    assert len(links) == 6

    for link in links:
        inertial = link.find('inertial')
        assert float(inertial.find('mass').get('value')) == pytest.approx(0.0545)

        origin = inertial.find('origin')
        xyz = [float(value) for value in origin.get('xyz').split()]
        assert xyz == pytest.approx(center_of_mass, abs=1e-6)
        assert origin.get('rpy') == link.find('visual/origin').get('rpy')
