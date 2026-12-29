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


@pytest.mark.parametrize(
    ('joint', 'com_x_sign'),
    # The coxa servo points into the body, the others along the leg.
    [('coxa', -1), ('femur', 1), ('tibia', 1)],
)
def test_servo_inertial_matches_datasheet_and_mesh(urdf_file, joint, com_x_sign):
    """Check the servo mass, and that its center of mass is inside its mesh."""
    urdf = subprocess.run(['xacro', urdf_file], capture_output=True, check=True, text=True).stdout
    links = [
        link
        for link in ET.fromstring(urdf).iter('link')
        if link.get('name').endswith(f'_{joint}_servo')
    ]
    assert len(links) == 6

    for link in links:
        inertial = link.find('inertial')
        assert float(inertial.find('mass').get('value')) == pytest.approx(0.060, abs=0.002)

        # Along the servo, the mesh spans 11.5 mm and 38.5 mm from the output axis.
        com_x = float(inertial.find('origin').get('xyz').split()[0])
        assert 0 < com_x * com_x_sign < 0.0385
        assert inertial.find('origin').get('rpy') == link.find('visual/origin').get('rpy')
